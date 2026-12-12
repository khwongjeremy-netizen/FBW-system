"""Regression checks for the customized flight calculation and its state records."""

from dataclasses import replace
import math
from pathlib import Path
import runpy
import unittest


ENGINE = Path(__file__).resolve().parents[1] / 'MY_physics_engine' / 'tiltrotor_modeling_physics_engine(TMPE).py'
TMPE = runpy.run_path(str(ENGINE))
Environment = TMPE['Environment']
FlightState = TMPE['FlightState']


class ScenarioPhysicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.aircraft = TMPE['Aircraft']()
        cls.polar = TMPE['XV15WingPylonPolar'].load((40, 25))
        cls.defaults = TMPE['FlightConfiguration'].from_aircraft(cls.aircraft)
        cls.short_flight = replace(cls.defaults, phase_durations_s=(.135, .226, .315))

    def fly(self, environment=None, *, initial=FlightState(height_agl_m=20), config=None, timestep=.1):
        return TMPE['simulate_flight'](
            self.aircraft, environment or Environment(windspeed=0, winddirection=0), self.polar,
            timestep, initial=initial, config=config or self.short_flight)

    def test_preprogrammed_flight_matches_historical_run(self):
        trace = self.fly(initial=FlightState(), config=replace(self.defaults, heading_target_deg=0))
        self.assertEqual(trace['transition_status'], 'COMPLETED')
        self.assertEqual(len(trace['frames']), 423)
        final = trace['frames'][-1]
        self.assertEqual(final['simulation_time_s'], 42)
        self.assertAlmostEqual(final['height_agl_m'], 69.42331969943474, places=6)
        self.assertAlmostEqual(final['north_distance_m'], 1326.6006011482073, places=6)
        self.assertAlmostEqual(final['north_velocity_mps'], 53.60281065778216, places=6)
        self.assertAlmostEqual(final['east_distance_m'], 0, places=6)

    def test_cardinal_wind_ned_and_air_relative_velocity(self):
        wind_velocity = TMPE['wind_velocity_ned']
        for bearing, expected in ((0, (-4, 0, 0)), (90, (0, -4, 0)),
                                  (180, (4, 0, 0)), (270, (0, 4, 0)), (360, (-4, 0, 0))):
            with self.subTest(bearing=bearing):
                self.assertEqual(wind_velocity(4, bearing), expected)
                environment = Environment(windspeed=4, winddirection=bearing)
                sample = self.fly(environment)['frames'][0]
                self.assertEqual(tuple(sample[f'wind_{axis}_mps'] for axis in ('north', 'east', 'down')), expected)
                self.assertEqual(tuple(sample[f'air_{axis}_mps'] for axis in ('north', 'east', 'down')),
                                 tuple(-component for component in expected))

    def test_density_scales_wing_loads_and_rotor_thrust(self):
        body_velocity = (20, 0, -5)
        wing = TMPE['integrated_wing_loads']
        light_wing = wing(self.polar, body_velocity, 1, 0, .1)
        dense_wing = wing(self.polar, body_velocity, 2, 0, .1)
        for field in ('q_pa', 'lift_n', 'drag_n'):
            self.assertNotEqual(light_wing[field], 0)
            self.assertAlmostEqual(dense_wing[field], 2 * light_wing[field])

        initial = FlightState(height_agl_m=20, ground_velocity_ned=body_velocity)
        light = self.fly(Environment(windspeed=0, air_density=1), initial=initial)['frames'][0]
        dense = self.fly(Environment(windspeed=0, air_density=2), initial=initial)['frames'][0]
        for field in ('q_pa', 'left_thrust_n', 'right_thrust_n'):
            self.assertAlmostEqual(dense[field], 2 * light[field])
        self.assertGreater(abs(dense['left_rotor_h_n']), abs(light['left_rotor_h_n']))

    def test_temperature_drives_freestream_and_tip_mach(self):
        initial = FlightState(height_agl_m=20, ground_velocity_ned=(20, 0, -5))
        cold = self.fly(Environment(windspeed=0, temperature=0), initial=initial)['frames'][0]
        warm = self.fly(Environment(windspeed=0, temperature=25), initial=initial)['frames'][0]
        for sample in (cold, warm):
            sound_speed = TMPE['speed_of_sound_mps'](sample['temperature_c'])
            self.assertAlmostEqual(sample['mach'], sample['airspeed_mps'] / sound_speed)
            self.assertAlmostEqual(sample['air_speed_of_sound_mps'], sound_speed)
        self.assertGreater(cold['mach'], warm['mach'])
        self.assertGreater(cold['left_rotor_tip_mach'], warm['left_rotor_tip_mach'])

    def test_heading_sets_body_transform_and_illustrative_command(self):
        initial = FlightState(height_agl_m=20, yaw=math.pi / 2, ground_velocity_ned=(0, 20, -5))
        trace = self.fly(Environment(windspeed=3, winddirection=90), initial=initial)
        first = trace['frames'][0]
        self.assertEqual(first['heading_deg'], 90)
        self.assertEqual(first['heading_target_deg'], 90)
        self.assertEqual(first['air_east_mps'], 23)
        self.assertAlmostEqual(first['body_u_mps'], 23)
        self.assertAlmostEqual(first['body_v_mps'], 0)
        self.assertAlmostEqual(first['commanded_forward_airspeed_mps'], 23)
        for row in trace['frames']:
            self.assertAlmostEqual(row['heading_deg'], 90)

    def test_phases_keep_state_and_use_partial_final_steps(self):
        initial = FlightState(height_agl_m=20, north_m=12, east_m=-7, ground_velocity_ned=(12, 8, -4),
                              roll=math.radians(2), pitch=math.radians(3), yaw=math.radians(34),
                              body_rates_rad_s=(.01, .02, .03))
        config = replace(self.short_flight, nacelle_start_deg=80, nacelle_end_deg=20)
        trace = self.fly(initial=initial, config=config)
        self.assertEqual(trace['transition_status'], 'COMPLETED')
        self.assertEqual(trace['total_duration_s'], sum(config.phase_durations_s))
        self.assertEqual(trace['simulated_duration_s'], trace['total_duration_s'])
        self.assertEqual(trace['frames'][-1]['simulation_time_s'], trace['total_duration_s'])
        last = None
        state_fields = ('north_distance_m', 'east_distance_m', 'height_agl_m', 'north_velocity_mps',
                        'east_velocity_mps', 'vertical_velocity_mps', 'roll_attitude_deg', 'pitch_attitude_deg',
                        'heading_deg', 'body_p_rad_s', 'body_q_rad_s', 'body_r_rad_s', 'simulation_time_s')
        for phase, duration in trace['phase_durations'].items():
            rows = [row for row in trace['frames'] if row['phase'] == phase]
            self.assertEqual(rows[0]['phase_time_s'], 0)
            self.assertEqual(rows[-1]['phase_time_s'], duration)
            self.assertAlmostEqual(sum(row['state_update_dt_s'] for row in rows[:-1]), duration)
            self.assertLess(rows[-2]['state_update_dt_s'], .1)
            if last is not None:
                self.assertEqual(tuple(last[k] for k in state_fields), tuple(rows[0][k] for k in state_fields))
            last = rows[-1]
        conversion = [row for row in trace['frames'] if row['phase'] == 'Conversion']
        self.assertEqual(conversion[0]['left_nacelle_deg'], 80)
        self.assertEqual(conversion[-1]['left_nacelle_deg'], 20)
        self.assertEqual(conversion[1]['nacelle_schedule_status'], 'PRESCRIBED LINEAR COMMAND')
        self.assertAlmostEqual(conversion[1]['left_nacelle_deg'], 80 + (20 - 80) * .1 / .226)

    def test_msl_elevation_leaves_agl_ground_effect_and_density_unchanged(self):
        low_elevation = Environment(windspeed=0, ground_elevation_msl_m=-14)
        high_elevation = Environment(windspeed=0, ground_elevation_msl_m=800)
        near = FlightState(height_agl_m=.1)
        low = self.fly(low_elevation, initial=near)['frames'][0]
        high = self.fly(high_elevation, initial=near)['frames'][0]
        above = self.fly(high_elevation, initial=replace(near, height_agl_m=20))['frames'][0]
        for sample, ground in ((low, -14), (high, 800), (above, 800)):
            self.assertEqual(sample['ground_elevation_msl_m'], ground)
            self.assertAlmostEqual(sample['altitude_msl_m'], ground + sample['height_agl_m'])
        for field in ('height_agl_m', 'left_hub_height_agl_m', 'air_density_kg_m3', 'left_in_plane_ground_effect_factor'):
            self.assertEqual(low[field], high[field])
        self.assertGreater(above['left_in_plane_ground_effect_factor'], high['left_in_plane_ground_effect_factor'])

    def test_strict_load_audit_retains_state_and_rpm_provenance(self):
        config = replace(self.short_flight, rotor_rpm=505, rpm_source='--rotor-rpm')
        environment = Environment(windspeed=4, winddirection=90, ground_elevation_msl_m=300)
        for height in (0, 30):
            with self.subTest(height=height):
                initial = FlightState(height_agl_m=height, north_m=12, east_m=4, yaw=math.pi / 2,
                                      ground_velocity_ned=(0, 40, -1))
                trace = TMPE['simulate_strict_scenario'](
                    self.aircraft, environment, self.polar, initial, config, .1, pitch_mode='user')
                self.assertEqual(trace['transition_status'], 'BLOCKED')
                self.assertEqual(trace['total_duration_s'], sum(config.phase_durations_s))
                self.assertEqual(trace['simulated_duration_s'], .226)
                self.assertEqual(trace['aircraft_motion_duration_s'], 0)
                self.assertIn('supported thrust/torque performance map', trace['transition_reason'])
                for row in trace['frames']:
                    self.assertEqual((row['north_distance_m'], row['east_distance_m']), (12, 4))
                    self.assertEqual(row['altitude_msl_m'], 300 + height)
                    self.assertIsNone(row.get('left_rotor_t_n'))
                final = trace['frames'][-1]
                self.assertEqual(final['phase'], 'Phase 2')
                self.assertEqual(final['simulation_time_s'], .226)
                self.assertEqual(final['left_rotor_rpm'], 505)
                self.assertEqual(final['left_rotor_rpm_source'], '--rotor-rpm')
                self.assertEqual(final['left_rotor_rpm_status'], 'USER-SUPPLIED / HELD FIXED')
                self.assertIn('User-supplied speed is held at 505 rpm', final['phase2_assumptions'])
                self.assertIsNone(final.get('lift_n'))
        self.assertEqual(self.aircraft.hover_rotor_rpm, self.defaults.rotor_rpm)

    def test_model_boundary_rejects_invalid_environment_and_timing(self):
        for field, value in (('windspeed', -1), ('windspeed', math.inf), ('winddirection', math.nan),
                             ('air_density', 0), ('air_density', -1), ('air_density', math.nan),
                             ('temperature', -273.15), ('temperature', math.inf), ('ground_elevation_msl_m', math.nan)):
            with self.subTest(field=field, value=value), self.assertRaises(ValueError):
                Environment(**{field: value})
        for timestep in (0, -.1, .001, .2, math.nan, math.inf):
            with self.subTest(timestep=timestep), self.assertRaisesRegex(ValueError, 'Timestep'):
                self.fly(timestep=timestep)
        for duration in (0, -1, math.nan, math.inf):
            with self.subTest(duration=duration), self.assertRaisesRegex(ValueError, 'phase durations'):
                self.fly(config=replace(self.defaults, phase_durations_s=(1, duration, 1)))
        with self.assertRaisesRegex(ValueError, 'Nacelle angle'):
            self.fly(config=replace(self.short_flight, nacelle_start_deg=100))


if __name__ == '__main__':
    unittest.main()

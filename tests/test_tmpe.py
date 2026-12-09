import csv
"""Kinematic sign/frame checks; no aircraft coefficient assumptions."""
import contextlib
import io
import json
from unittest.mock import patch
import importlib.util
import math
from pathlib import Path
import sys
import tempfile
import shutil
import xml.etree.ElementTree as ET
import unittest

path = Path(__file__).resolve().parents[1] / 'MY_physics_engine' / 'tiltrotor_modeling_physics_engine(TMPE).py'
spec = importlib.util.spec_from_file_location('tmpe', path)
tmpe = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = tmpe
spec.loader.exec_module(tmpe)


class AoATests(unittest.TestCase):
    def flow(self, velocity=(50, 0, 0), angles=(0, 0, 0), incidence=3, wind=0, direction=0):
        return tmpe.calculate_aoa(tmpe.AircraftState(velocity, *map(math.radians, angles)),
                                  tmpe.Environment(windspeed=wind, winddirection=direction), incidence)

    def test_planar_signs(self):
        self.assertAlmostEqual(math.degrees(self.flow()['alpha']), 3)
        self.assertAlmostEqual(math.degrees(self.flow(angles=(0, 10, 0))['alpha']), 13)
        gamma = math.radians(7)
        velocity = (50 * math.cos(gamma), 0, -50 * math.sin(gamma))
        self.assertAlmostEqual(math.degrees(self.flow(velocity, (0, 10, 0))['alpha']), 6)

    def test_yaw_and_roll(self):
        f = self.flow((0, 50, 0), (0, 0, 90))
        self.assertAlmostEqual(f['body'][0], 50)
        self.assertAlmostEqual(math.degrees(f['alpha']), 3)
        f = self.flow((0, 0, 10), (90, 0, 0), incidence=0)
        self.assertAlmostEqual(f['body'][1], 10)
        self.assertIsNone(f['alpha'])

    def test_rotation_is_orthonormal(self):
        matrix = tmpe.world_to_body_matrix(tmpe.AircraftState(roll=.3, pitch=-.6, yaw=1.2))
        for i in range(3):
            for j in range(3):
                self.assertAlmostEqual(sum(matrix[i][k] * matrix[j][k] for k in range(3)), float(i == j))
        # Body forward expressed in NED must transform back to body forward.
        world_forward = tuple(matrix[0])
        for actual, expected in zip(tmpe.transform(matrix, world_forward), (1, 0, 0)):
            self.assertAlmostEqual(actual, expected)

    def test_wind_from_and_subtraction(self):
        f = self.flow(wind=10, direction=0)
        self.assertEqual(f['air_world'], (60, 0, 0))
        f = self.flow(wind=10, direction=180)
        self.assertAlmostEqual(f['speed'], 40)

    def test_undefined_and_zero_force(self):
        f = self.flow((0, 0, 0))
        self.assertIsNone(f['alpha'])
        self.assertEqual(tmpe.wing_aerodynamics(f)['force_body_n'], (0, 0, 0))
        for velocity in ((0, 10, 0), (1e-8, 0, 0)):
            f = self.flow(velocity)
            self.assertIsNone(f['alpha'])
            self.assertIsNone(tmpe.wing_aerodynamics(f)['force_body_n'])

    def test_co_moving_air(self):
        self.assertIsNone(self.flow((-5, 0, 0), wind=5)['alpha'])

    def test_missing_geometry_and_unsupported_regimes(self):
        self.assertIsNone(self.flow(incidence=None)['alpha'])
        for velocity in ((-50, 0, 0), (0, 0, 50), (50, 0, 0)):
            f = self.flow(velocity)
            self.assertIsNotNone(f['alpha'])
            self.assertIsNone(tmpe.wing_aerodynamics(f)['force_body_n'])
        self.assertAlmostEqual(abs(math.degrees(self.flow((-50, 0, 0), incidence=0)['alpha'])), 180)

    def test_nonfinite_rejected(self):
        with self.assertRaises(ValueError):
            self.flow((float('nan'), 0, 0))


class GeometryRecoveryTests(unittest.TestCase):
    def test_citations_and_datum_coordinates(self):
        aircraft = tmpe.Aircraft()
        for item in aircraft.geometry_recovery.values():
            self.assertTrue(item['url'].startswith('https://ntrs.nasa.gov/'))
            self.assertTrue(item['location'])
            self.assertEqual(item['status'], 'user_supplied_unverified')
        self.assertAlmostEqual(aircraft.rotor_hub_positions['left'][0], 290 / 12)
        self.assertAlmostEqual(aircraft.rotor_hub_positions['left'][1], -193 / 12)
        self.assertAlmostEqual(aircraft.rotor_hub_positions['right'][2], 86.75 / 12)
        self.assertEqual(aircraft.fuselage_width_range_ft, (5.0, 5.2))
        self.assertIsNone(aircraft.fuselage_width_ft)
        self.assertAlmostEqual(aircraft.fuselage_height_ft, 74 / 12)
        self.assertIsNone(aircraft.isolated_nacelle_polars)

    def test_length_units_and_invalid_data(self):
        for unit, value in [('in', 12), ('ft', 1), ('m', .3048)]:
            self.assertAlmostEqual(tmpe.recovery_length_ft({'x': {'value': value, 'unit': unit}}, 'x'), 1)
        for unit, value in [('deg', 1), ('ft', 'nan')]:
            with self.assertRaises(ValueError):
                tmpe.recovery_length_ft({'x': {'value': value, 'unit': unit}}, 'x')


class LoadingDiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.directory = Path(self.temp.name)
        self.patch = patch.object(tmpe, 'DATA_DIR', self.directory)
        self.patch.start()
        self.addCleanup(self.patch.stop)

    def load(self, xml=None, path='value', unit='ft'):
        if xml is not None:
            (self.directory / 'sample.xml').write_text(xml)
        records = {}
        value = tmpe.load_parameter(records, 'sample', 'sample.xml', path, unit, 'Sample length')
        return value, records['sample']

    def test_missing_file_element_attribute_and_empty_value(self):
        for xml, path, status in [
            (None, 'value', 'MISSING'),
            ('<root/>', 'value', 'MISSING'),
            ('<root><value/></root>', 'value/@length', 'MISSING'),
            ('<root><value> </value></root>', 'value', 'INVALID'),
        ]:
            with self.subTest(xml=xml, path=path):
                value, row = self.load(xml, path)
                self.assertIsNone(value)
                self.assertEqual(row['status'], status)
                self.assertEqual(row['path'], path)
                self.assertTrue(row['reason'])

    def test_invalid_syntax_numbers_and_units(self):
        for xml in ['<root>', '<root><value unit="ft">abc</value></root>',
                    '<root><value unit="ft">nan</value></root>',
                    '<root><value unit="ft">inf</value></root>',
                    '<root><value unit="deg">3</value></root>',
                    '<root><value>3</value></root>']:
            with self.subTest(xml=xml):
                value, row = self.load(xml)
                self.assertIsNone(value)
                self.assertEqual(row['status'], 'INVALID')

    def test_conversion_metadata_zero_and_attribute(self):
        value, row = self.load('<root source="S2" status="user_supplied_unverified"><value unit="in" location="p. 12">12</value></root>')
        self.assertEqual(value, 1)
        self.assertEqual(row['status'], 'UNVERIFIED')
        self.assertEqual(row['citation']['source'], 'S2')
        self.assertEqual(row['citation']['location'], 'p. 12')
        self.assertEqual(row['source_unit'], 'in')
        value, row = self.load('<root><value length="0" length_unit="ft"/></root>', 'value/@length')
        self.assertEqual(value, 0)
        self.assertEqual(row['status'], 'LOADED')

    def test_recovery_failure_isolated_and_attributes_always_exist(self):
        original = Path(__file__).resolve().parents[1] / 'MY_physics_engine' / 'data(v.2)'
        for filename in ('geometry.xml', 'rotor.xml', 'mass.xml'):
            shutil.copyfile(original / filename, self.directory / filename)
        path = self.directory / 'geometry.xml'
        tree = ET.parse(path)
        tree.find("notebooklm_geometry_recovery/item[@name='hub_left_fs_in']").text = 'bad'
        tree.write(path)
        aircraft = tmpe.Aircraft()
        self.assertIsNone(aircraft.rotor_hub_positions)
        self.assertEqual(aircraft.diagnostics['rotor_hub_positions']['status'], 'INVALID')
        self.assertEqual(aircraft.rotor_radius_ft, 12.5)
        self.assertEqual(aircraft.wing_incidence_deg, 3)
        tree.find("notebooklm_geometry_recovery/item[@name='hub_left_fs_in']").text = '290'
        tree.find("notebooklm_geometry_recovery/item[@name='hub_left_fs_in']").set('unit', 'deg')
        tree.write(path)
        aircraft = tmpe.Aircraft()
        self.assertIsNone(aircraft.rotor_hub_positions)
        self.assertIn('Unsupported length unit', aircraft.diagnostics['geometry_recovery.hub_left_fs_in']['reason'])
        section = tree.find('notebooklm_geometry_recovery')
        section.remove(section.find("item[@name='hub_left_fs_in']"))
        tree.write(path)
        aircraft = tmpe.Aircraft()
        self.assertIsNone(aircraft.rotor_hub_positions)
        self.assertEqual(aircraft.diagnostics['geometry_recovery.hub_left_fs_in']['status'], 'MISSING')
        self.assertIn("[@name='hub_left_fs_in']", aircraft.diagnostics['geometry_recovery.hub_left_fs_in']['path'])
        path.write_text('<broken>')
        aircraft = tmpe.Aircraft()
        self.assertEqual(aircraft.diagnostics['geometry_recovery']['status'], 'INVALID')
        self.assertEqual(aircraft.diagnostics['wing_incidence_deg']['status'], 'INVALID')
        path.unlink()
        aircraft = tmpe.Aircraft()
        self.assertIsNone(aircraft.wing_incidence_deg)
        self.assertIsNone(aircraft.fuselage_width_range_ft)
        self.assertIsNone(aircraft.rotor_radius_ft)
        self.assertEqual(aircraft.diagnostics['wing_incidence_deg']['status'], 'MISSING')


class DiagnosticReportTests(unittest.TestCase):
    def run_main(self, flags):
        output = io.StringIO()
        with patch('builtins.input', side_effect=[''] * 5 + ['5', '2']), contextlib.redirect_stdout(output):
            tmpe.main(['--rotor-model', 'prototype-fixed-ct', '--transition-strict'] + flags)
        return output.getvalue()

    def test_output_modes(self):
        normal = self.run_main([])
        diagnostics = self.run_main(['--diagnostics'])
        verbose = self.run_main(['--verbose'])
        both = self.run_main(['--diagnostics', '--verbose'])
        for output in (normal, diagnostics, verbose, both):
            self.assertIn('LEFT PROPROTOR', output)
            self.assertIn('AIRCRAFT WEIGHT', output)
            self.assertIn('TAKEOFF STATUS         : AIRBORNE', output)
        self.assertNotIn('DIAGNOSTIC REPORT', normal)
        self.assertNotIn('calculation trace', normal)
        self.assertIn('DIAGNOSTIC REPORT', diagnostics)
        self.assertNotIn('calculation trace', diagnostics)
        self.assertIn('calculation trace', verbose)
        self.assertNotIn('DIAGNOSTIC REPORT', verbose)
        self.assertEqual(both.count('DIAGNOSTIC REPORT'), 1)
        self.assertEqual(both.count('calculation trace'), 1)
        self.assertIn('geometry/wing/incidence', diagnostics)
        self.assertIn('not used in live physics', diagnostics)
        self.assertIn('UNVERIFIED', diagnostics)

    def test_actual_physics_statuses(self):
        for velocity, incidence, expected in [
            ((0, 0, 0), 3, 'CALCULATED'),
            ((50, 0, 0), 3, 'UNAVAILABLE'),
            ((-50, 0, 0), 3, 'UNSUPPORTED'),
            ((0, 10, 0), 3, 'UNSUPPORTED'),
            ((1e-8, 0, 0), 3, 'UNAVAILABLE'),
            ((50, 0, 0), None, 'UNAVAILABLE'),
        ]:
            with self.subTest(velocity=velocity, incidence=incidence):
                flow = tmpe.calculate_aoa(tmpe.AircraftState(velocity), tmpe.Environment(windspeed=0), incidence)
                aero = tmpe.wing_aerodynamics(flow)
                before = dict(flow)
                results = tmpe.physics_diagnostics(flow, aero)
                self.assertEqual(results['Wing lift'][0], expected)
                self.assertEqual(results['Wing AoA'][0], 'CALCULATED' if flow['alpha'] is not None else 'UNAVAILABLE')
                self.assertEqual(flow, before)
                self.assertEqual(results['Rotor thrust'][0], 'NOT IMPLEMENTED')

    def test_missing_incidence_report_includes_exact_source(self):
        aircraft = tmpe.Aircraft()
        aircraft.wing_incidence_deg = None
        aircraft.diagnostics['wing_incidence_deg'].update(status='INVALID', value=None, reason='ValueError: invalid float')
        flow = tmpe.calculate_aoa(tmpe.AircraftState(), tmpe.Environment(), None)
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            tmpe.report_diagnostics(aircraft, flow, tmpe.wing_aerodynamics(flow))
        text = output.getvalue()
        self.assertIn('Wing AoA: UNAVAILABLE', text)
        self.assertIn('geometry.xml :: geometry/wing/incidence — ValueError: invalid float', text)


class VerticalTakeoffTests(unittest.TestCase):
    def test_design_mass_and_weight_independent_units(self):
        self.assertEqual(tmpe.takeoff_mass_kg(1), .45359237)
        mass = tmpe.takeoff_mass_kg(13000)
        self.assertAlmostEqual(mass, 5896.70081)
        self.assertAlmostEqual(mass * tmpe.G, 13000 * 4.4482216152605)
        self.assertIsNone(tmpe.takeoff_mass_kg(None))
        for value in (0, -1, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                tmpe.takeoff_mass_kg(value)

    def test_left_right_models_do_not_invent_thrust_from_ratings(self):
        aircraft = tmpe.Aircraft()
        for side in ('left', 'right'):
            row = tmpe.calculate_proprotor(side, aircraft, tmpe.Environment())
            self.assertEqual(row['status'], 'UNAVAILABLE')
            self.assertIsNone(row['value'])
            self.assertIsNone(row['rotor_shaft_power_w'])
            self.assertIn(side, row['reason'])
            self.assertIn('mast power', row['reason'])
        aircraft.engine_takeoff_shp = None
        row = tmpe.calculate_proprotor('left', aircraft, tmpe.Environment())
        self.assertIn('engine takeoff rating', row['reason'])
        self.assertEqual(aircraft.nacelle_angle_deg, 90)
        self.assertEqual(aircraft.diagnostics['nacelle_angle_deg']['citation']['source'], 'S14')

    def test_rotor_vector_directions(self):
        for angle, expected in [(0, (100, 0, 0)), (90, (0, 0, -100)),
                                (180, (-100, 0, 0)), (45, (math.sqrt(5000), 0, -math.sqrt(5000)))]:
            for actual, reference in zip(tmpe.rotor_force_body_n(100, angle), expected):
                self.assertAlmostEqual(actual, reference)
        self.assertIsNone(tmpe.rotor_force_body_n(None, 90))
        with self.assertRaises(ValueError):
            tmpe.rotor_force_body_n(-10, 90)

    def test_force_balance_projects_each_rotor_and_other_loads(self):
        row = tmpe.vertical_force_balance(10, 100, 200, 90, 30, -20)
        self.assertAlmostEqual(row['total_rotor_vertical_force_n'], 200)
        self.assertAlmostEqual(row['net_vertical_force_n'], 180 - 10 * tmpe.G)
        self.assertAlmostEqual(row['vertical_acceleration_mps2'], 18 - tmpe.G)
        self.assertIsNone(tmpe.vertical_force_balance(10, None, 200, other_vertical_force_n=0)['value'])
        self.assertIsNone(tmpe.vertical_force_balance(10, 100, 200)['value'])

    def test_ground_support_and_liftoff_threshold(self):
        for net in (-100, 0):
            row = tmpe.integrate_vertical(0, 0, 10, net, .1)
            self.assertEqual(row['takeoff_status'], 'GROUNDED')
            self.assertEqual(row['height_agl_m'], 0)
            self.assertEqual(row['vertical_acceleration_mps2'], 0)
            self.assertEqual(row['ground_support_n'], -net)
        row = tmpe.integrate_vertical(0, 0, 10, 20, .5)
        self.assertEqual(row['takeoff_status'], 'AIRBORNE')
        self.assertAlmostEqual(row['height_agl_m'], .25)
        self.assertAlmostEqual(row['vertical_velocity_mps'], 1)
        self.assertEqual(row['ground_support_n'], 0)

    def test_constant_force_trajectory_and_ground_constraint(self):
        row = tmpe.integrate_vertical(4, 3, 10, -20, .5)
        self.assertAlmostEqual(row['height_agl_m'], 5.25)
        self.assertAlmostEqual(row['vertical_velocity_mps'], 2)
        row = tmpe.integrate_vertical(.1, -2, 10, -20, 1)
        self.assertEqual(row['height_agl_m'], 0)
        self.assertEqual(row['vertical_velocity_mps'], 0)
        with self.assertRaises(ValueError):
            tmpe.integrate_vertical(0, 0, 10, 0, 0)

    def test_unknown_force_does_not_advance_or_become_zero(self):
        row = tmpe.integrate_vertical(3, 2, 10, None, .1)
        self.assertEqual(row['height_agl_m'], 3)
        self.assertEqual(row['vertical_velocity_mps'], 2)
        self.assertIsNone(row['vertical_acceleration_mps2'])
        self.assertFalse(row['advanced'])
        result = tmpe.simulate_takeoff(tmpe.Aircraft(), tmpe.Environment())
        self.assertEqual(result['elapsed_s'], 0)
        self.assertEqual(result['history'], [])
        self.assertEqual(result['motion']['takeoff_status'], 'UNAVAILABLE')

    def test_time_loop_against_analytic_synthetic_force_case(self):
        # Synthetic mechanics case; these thrusts are NOT XV-15 reference data.
        aircraft = tmpe.Aircraft()
        mass = tmpe.takeoff_mass_kg(aircraft.design_gross)
        def forces(time, height, velocity):
            thrust = mass * (tmpe.G + 2) / 2
            return dict(left_proprotor_thrust_n=thrust, right_proprotor_thrust_n=thrust,
                        other_vertical_force_n=0)
        for dt in (.1, .3, 2):
            result = tmpe.simulate_takeoff(aircraft, tmpe.Environment(), 1, dt, forces)
            self.assertAlmostEqual(result['elapsed_s'], 1)
            self.assertAlmostEqual(result['motion']['height_agl_m'], 1)
            self.assertAlmostEqual(result['motion']['vertical_velocity_mps'], 2)
        aircraft.wing_incidence_deg = None
        result = tmpe.simulate_takeoff(aircraft, tmpe.Environment(), 1, .1, forces)
        self.assertAlmostEqual(result['motion']['height_agl_m'], 1)

    def test_missing_mass_and_unsupported_configuration(self):
        aircraft = tmpe.Aircraft()
        aircraft.design_gross = None
        result = tmpe.simulate_takeoff(aircraft, tmpe.Environment())
        self.assertIsNone(result['takeoff_mass_kg'])
        self.assertEqual(result['elapsed_s'], 0)
        aircraft = tmpe.Aircraft()
        aircraft.nacelle_angle_deg = 45
        result = tmpe.simulate_takeoff(aircraft, tmpe.Environment())
        self.assertEqual(result['motion']['status'], 'UNSUPPORTED')
        self.assertEqual(result['elapsed_s'], 0)

    def test_loop_time_controls_and_unavailable_later_step(self):
        aircraft = tmpe.Aircraft()
        mass = tmpe.takeoff_mass_kg(aircraft.design_gross)
        def forces(time, height, velocity):
            thrust = mass * (tmpe.G + 2) / 2 if time == 0 else None
            return dict(left_proprotor_thrust_n=thrust, right_proprotor_thrust_n=thrust,
                        other_vertical_force_n=0)
        result = tmpe.simulate_takeoff(aircraft, tmpe.Environment(), 1, .1, forces)
        self.assertAlmostEqual(result['elapsed_s'], .1)
        self.assertAlmostEqual(result['motion']['height_agl_m'], .01)
        self.assertEqual(result['motion']['status'], 'UNAVAILABLE')
        result = tmpe.simulate_takeoff(aircraft, tmpe.Environment(), 0, .1, forces)
        self.assertEqual(result['elapsed_s'], 0)
        self.assertEqual(result['motion']['height_agl_m'], 0)
        self.assertEqual(result['motion']['takeoff_status'], 'GROUNDED')
        for duration, dt in [(-1, .1), (1, 0), (1, float('nan'))]:
            with self.assertRaises(ValueError):
                tmpe.simulate_takeoff(aircraft, tmpe.Environment(), duration, dt)


class IdealHoverTests(unittest.TestCase):
    def test_reference_calculations_and_known_rotor_projections(self):
        aircraft = tmpe.Aircraft()
        takeoff = tmpe.simulate_takeoff(aircraft, tmpe.Environment())
        takeoff['nacelle_angle_deg'] = 30
        takeoff['left']['value'] = 100
        takeoff['right']['value'] = 200
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            tmpe.report_xv15_calculations(aircraft, takeoff)
            takeoff['right']['value'] = None
            tmpe.report_xv15_calculations(aircraft, takeoff)
        report = output.getvalue()
        for line in (
            'Disk area per rotor: CALCULATED — 45.60 m²',
            'Hover tip speed: CALCULATED — 225.42 m/s',
            'Geometric solidity: CALCULATED — 0.0891',
            'Total rotor thrust required: CALCULATED — 62179.44 N',
            'Thrust required per rotor: CALCULATED — 31089.72 N',
            'Downward wing download: CALCULATED — 4352.56 N',
            'Hover shaft torque per rotor: APPROXIMATE — 11960.61 N·m',
            'Provisional geometry inputs — 25 ft diameter, 3 blades per rotor, 14 in chord, 565 hover RPM.',
            'Phase 1 rotor components (forward/up) at 30°',
            'Total: CALCULATED from available thrust — 259.81 / 150.00 N',
            'Total: UNAVAILABLE — both rotor projections required',
        ):
            self.assertIn(line, report)

    def test_analytic_disk_and_power_identity(self):
        # Hypothetical disk: area 2 m², rho 1, vi 3 -> T 36 N, Pi 108 W.
        row = tmpe.ideal_hover_from_induced_power(math.sqrt(8 / math.pi), 1, 108)
        self.assertAlmostEqual(row['value'], 36)
        self.assertAlmostEqual(row['induced_velocity_mps'], 3)
        self.assertAlmostEqual(row['value'] * row['induced_velocity_mps'], 108)
        self.assertEqual(tmpe.ideal_hover_from_induced_power(2, 1, 0)['value'], 0)

    def test_explicit_separate_side_power_chain(self):
        aircraft = tmpe.Aircraft()
        env = tmpe.Environment(windspeed=0)
        left = tmpe.estimate_proprotor_hover('left', aircraft, env,
            engine_power_w=1000, transmission_efficiency=.8, ideal_power_fraction=.5)
        right = tmpe.estimate_proprotor_hover('right', aircraft, env,
            engine_power_w=8000, transmission_efficiency=.8, ideal_power_fraction=.5)
        self.assertEqual(left['rotor_shaft_power_w'], 800)
        self.assertEqual(left['induced_power_w'], 400)
        self.assertAlmostEqual(right['value'] / left['value'], 4)
        self.assertEqual(tmpe.calculate_proprotor('left', aircraft, env)['status'], 'UNAVAILABLE')
        self.assertAlmostEqual(aircraft.transmission_efficiency, .93)
        self.assertEqual(aircraft.diagnostics['transmission_efficiency']['citation']['source'], 'S2')
        missing = tmpe.estimate_proprotor_hover('left', aircraft, env,
            engine_power_w=None, transmission_efficiency=.93, ideal_power_fraction=1)
        self.assertIsNone(missing['thrust_n'])

    def test_invalid_inputs(self):
        for diameter, density, power in [(0, 1, 1), (1, 0, 1), (1, 1, -1),
                                         (float('nan'), 1, 1), (1, 1, float('inf'))]:
            with self.assertRaises(ValueError):
                tmpe.ideal_hover_from_induced_power(diameter, density, power)
        for eta, fraction in [(0, 1), (1.1, 1), (1, 0), (1, 1.1)]:
            with self.assertRaises(ValueError):
                tmpe.estimate_proprotor_hover('left', tmpe.Aircraft(), tmpe.Environment(),
                    engine_power_w=100, transmission_efficiency=eta, ideal_power_fraction=fraction)

    def test_hypothetical_vertical_balance_thresholds(self):
        # Arbitrary 10 kg body and prescribed forces, NOT XV-15 predictions.
        for ratio in (.8, 1, 1.2):
            thrust = ratio * 10 * tmpe.G / 2
            row = tmpe.vertical_force_balance(10, thrust, thrust, other_vertical_force_n=0)
            self.assertAlmostEqual(row['net_vertical_force_n'], (ratio - 1) * 10 * tmpe.G)
            self.assertAlmostEqual(row['vertical_acceleration_mps2'], (ratio - 1) * tmpe.G)

    def test_opt_in_report_keeps_takeoff_unavailable(self):
        output = io.StringIO()
        with patch('builtins.input', side_effect=[''] * 5 + ['5', '2']), contextlib.redirect_stdout(output):
            tmpe.main(['--ideal-rated-hover', '--diagnostics', '--rotor-model', 'unsupported', '--transition-strict'])
        text = output.getvalue()
        self.assertIn('NOT XV-15 PREDICTIONS', text)
        self.assertIn('takeoff not simulated', text)
        for label in ('engine_power_w', 'rotor_shaft_power_w', 'induced_power_w', 'thrust_n'):
            self.assertIn(label, text)
        self.assertIn(f'{1460 * .93 * tmpe.SHP_TO_W:.2f} W', text)
        self.assertIn('STATIC OGE HOVER EQUILIBRIUM', text)

    def test_design_hover_equilibrium_includes_download(self):
        aircraft = tmpe.Aircraft()
        environment = tmpe.Environment(air_density=1.225)
        row = tmpe.calculate_hover_equilibrium(aircraft, environment)
        thrust = row['Total thrust'][0]
        self.assertAlmostEqual(thrust - row['Wing download'][0], 13000 * tmpe.LB_TO_KG * tmpe.G)
        self.assertAlmostEqual(row['Induced velocity'][0] / .3048, 54.72, delta=.02)
        self.assertAlmostEqual(row['CT / solidity'][0], .123, places=3)
        aircraft.hover_download_fraction = 1
        with self.assertRaisesRegex(ValueError, 'download fraction'):
            tmpe.calculate_hover_equilibrium(aircraft, environment)


class FixedCTPrototypeTests(unittest.TestCase):
    def setUp(self):
        self.aircraft = tmpe.Aircraft()
        self.environment = tmpe.Environment(windspeed=0)

    def rotor(self, side='left', **kwargs):
        return tmpe.calculate_proprotor(side, self.aircraft, self.environment,
                                       rotor_model='prototype-fixed-ct', **kwargs)

    def simulate(self, **kwargs):
        return tmpe.simulate_takeoff(self.aircraft, self.environment,
                                     rotor_model='prototype-fixed-ct', **kwargs)

    def test_conversions_and_independent_numerical_reference(self):
        row = self.rotor()
        self.assertAlmostEqual(row['diameter_m'], 7.62)
        self.assertAlmostEqual(row['radius_m'], 3.81)
        self.assertAlmostEqual(row['angular_speed_rad_s'], 59.16666164260777)
        self.assertAlmostEqual(row['disk_area_m2'], 45.60367311877479)
        # Independently evaluated SI reference for CT=.0102, rho=1.225,
        # D=7.62 m and n=565/60 revolutions/s. Not flight-test data.
        self.assertAlmostEqual(row['value'], 28956.106644071755, places=7)
        self.assertAlmostEqual(row['value'], 28956, delta=1)
        self.assertNotEqual(row['disk_area_m2'], self.aircraft.rotor_disk_area_ft2 * .09290304)
        self.assertEqual(self.aircraft.diagnostics['prototype_thrust_coefficient']['status'], 'UNVERIFIED')
        self.assertIsNone(row['rotor_shaft_power_w'])
        # A unit-radius disk, Omega=1 rad/s, rho=1, CT=1 -> T=pi N.
        self.aircraft.rotor_diameter_ft = 2 / .3048
        self.aircraft.hover_rotor_rpm = 60 / (2 * math.pi)
        self.environment.air_density = 1
        self.assertAlmostEqual(self.rotor(ct_override=1)['value'], math.pi)

    def test_independent_sides_and_input_scaling(self):
        left = self.rotor('left')
        right = self.rotor('right', ct_override=.0204)
        self.assertEqual(left['side'], 'left')
        self.assertEqual(right['side'], 'right')
        self.assertAlmostEqual(right['value'], 2 * left['value'])
        self.assertEqual(self.aircraft.prototype_thrust_coefficient, .0102)
        self.assertEqual(self.rotor('left')['value'], left['value'])
        self.environment.air_density *= .5
        self.assertAlmostEqual(self.rotor()['value'], left['value'] / 2)
        self.environment.air_density *= 2
        self.aircraft.hover_rotor_rpm *= 2
        self.assertAlmostEqual(self.rotor()['value'], left['value'] * 4)
        self.aircraft.rotor_diameter_ft *= 2
        self.assertAlmostEqual(self.rotor()['value'], left['value'] * 64)

    def test_baseline_near_balance_and_vertical_trajectory(self):
        result = self.simulate(duration_s=5, timestep_s=.3)
        balance, motion = result['balance'], result['motion']
        self.assertAlmostEqual(balance['aircraft_weight_n'], 57826.8809983865)
        self.assertAlmostEqual(balance['net_vertical_force_n'], 85.33228975701059)
        self.assertLess(balance['net_vertical_force_n'] / balance['aircraft_weight_n'], .002)
        self.assertAlmostEqual(motion['vertical_acceleration_mps2'], .014471192028650777)
        self.assertAlmostEqual(motion['height_agl_m'], .1808899003581349)
        self.assertAlmostEqual(motion['vertical_velocity_mps'], .0723559601432539)
        self.assertEqual(result['elapsed_s'], 5)
        self.assertIn('excluded', result['excluded_loads'])
        self.assertTrue(self.aircraft.diagnostics['prototype_thrust_coefficient']['used'])

    def test_ground_contact_equilibrium_and_motion_with_override(self):
        grounded = self.simulate(ct_override=.009)
        self.assertEqual(grounded['motion']['height_agl_m'], 0)
        self.assertEqual(grounded['motion']['vertical_acceleration_mps2'], 0)
        self.assertGreater(grounded['motion']['ground_support_n'], 0)
        baseline = self.rotor()['value']
        weight = tmpe.takeoff_mass_kg(self.aircraft.design_gross) * tmpe.G
        equilibrium_ct = .0102 * weight / (2 * baseline)
        hover = self.simulate(ct_override=equilibrium_ct)
        self.assertAlmostEqual(hover['motion']['height_agl_m'], 0, places=10)
        climb = self.simulate(ct_override=.012, duration_s=2)
        acceleration = climb['balance']['net_vertical_force_n'] / climb['takeoff_mass_kg']
        self.assertAlmostEqual(climb['motion']['height_agl_m'], 2 * acceleration)
        self.assertGreater(climb['motion']['height_agl_m'], 0)
        self.assertFalse(self.aircraft.diagnostics['prototype_thrust_coefficient']['used'])

    def test_missing_and_invalid_parameters(self):
        for obj, name, label in ((self.aircraft, 'rotor_diameter_ft', 'rotor_diameter_ft'),
                                  (self.aircraft, 'hover_rotor_rpm', 'hover_rotor_rpm'),
                                  (self.aircraft, 'prototype_thrust_coefficient', 'thrust_coefficient'),
                                  (self.environment, 'air_density', 'air_density')):
            original = getattr(obj, name)
            for value in (None, -1, float('nan'), float('inf'), 'bad'):
                with self.subTest(name=name, value=value):
                    setattr(obj, name, value)
                    row = self.rotor()
                    self.assertIsNone(row['value'])
                    self.assertIn(label, row['reason'])
            setattr(obj, name, original)
        for obj, name in ((self.aircraft, 'rotor_diameter_ft'), (self.environment, 'air_density')):
            original = getattr(obj, name)
            setattr(obj, name, 0)
            self.assertEqual(self.rotor()['status'], 'UNAVAILABLE')
            setattr(obj, name, original)
        self.assertEqual(self.rotor(ct_override=0)['value'], 0)
        self.aircraft.hover_rotor_rpm = 0
        self.assertEqual(self.rotor()['value'], 0)

    def test_missing_xml_ct_stops_simulation_without_fallback(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)
            for path in tmpe.DATA_DIR.glob('*.xml'):
                shutil.copyfile(path, target / path.name)
            path = target / 'rotor.xml'
            tree = ET.parse(path)
            section = tree.find('proprotor_and_drive_system/prototype_thrust_model')
            section.remove(section.find('thrust_coefficient'))
            tree.write(path)
            with patch.object(tmpe, 'DATA_DIR', target):
                self.aircraft = tmpe.Aircraft()
                result = self.simulate()
                self.assertEqual(result['elapsed_s'], 0)
                self.assertEqual(result['motion']['takeoff_status'], 'UNAVAILABLE')
                self.assertIn('missing thrust_coefficient', result['left']['reason'])
                self.assertEqual(self.aircraft.diagnostics['prototype_thrust_coefficient']['status'], 'MISSING')
                self.assertEqual(self.simulate(ct_override=.0102)['elapsed_s'], 5)

    def test_default_mode_and_excluded_wind_and_power(self):
        self.assertEqual(tmpe.calculate_proprotor('left', self.aircraft, self.environment)['status'], 'UNAVAILABLE')
        self.assertEqual(tmpe.simulate_takeoff(self.aircraft, self.environment)['elapsed_s'], 0)
        self.aircraft.engine_takeoff_shp = None
        self.assertEqual(self.rotor()['status'], 'CALCULATED')
        reference = self.simulate()
        self.environment.windspeed = 50
        self.assertEqual(self.simulate()['motion'], reference['motion'])
        self.aircraft.nacelle_angle_deg = 45
        tilted = self.simulate()
        self.assertEqual(tilted['motion']['status'], 'UNSUPPORTED')
        self.assertAlmostEqual(tilted['balance']['total_rotor_vertical_force_n'],
                               2 * self.rotor()['value'] * math.sin(math.pi / 4))
        with self.assertRaises(ValueError):
            self.rotor('middle')
        with self.assertRaises(ValueError):
            tmpe.simulate_takeoff(self.aircraft, self.environment, ct_override=.01)
        with self.assertRaises(ValueError):
            self.simulate(force_provider=lambda *args: {})

    def test_requested_ct_scenarios_and_explicit_fixed_cli(self):
        thrusts = []
        for ct, status in ((.0100, 'GROUNDED'), (.0102, 'AIRBORNE'), (.0110, 'AIRBORNE')):
            result = self.simulate(ct_override=ct)
            balance, motion = result['balance'], result['motion']
            total = result['left']['value'] + result['right']['value']
            thrusts.append(total)
            self.assertAlmostEqual(balance['total_rotor_vertical_force_n'], total)
            self.assertAlmostEqual(balance['net_vertical_force_n'], total - balance['aircraft_weight_n'])
            self.assertEqual(motion['takeoff_status'], status)
            self.assertAlmostEqual(result['elapsed_s'], 5)
            self.assertTrue(all(row['height_agl_m'] >= 0 for row in result['history']))
        self.assertEqual(thrusts, sorted(thrusts))
        output = io.StringIO()
        with patch('builtins.input', side_effect=[''] * 5 + ['5', '2']), contextlib.redirect_stdout(output):
            tmpe.main(['--rotor-model', 'prototype-fixed-ct', '--transition-strict'])
        self.assertIn(tmpe.PROTOTYPE_LABEL, output.getvalue())
        self.assertIn('TAKEOFF STATUS         : AIRBORNE', output.getvalue())

    def test_cli_labels_and_override_validation(self):
        output = io.StringIO()
        with patch('builtins.input', side_effect=[''] * 5 + ['5', '2']), contextlib.redirect_stdout(output):
            tmpe.main(['--rotor-model', 'prototype-fixed-ct', '--prototype-ct', '.009', '--diagnostics',
                       '--transition-strict'])
        text = output.getvalue()
        self.assertIn(tmpe.PROTOTYPE_LABEL, text)
        self.assertIn('Fixed CT: 0.009', text)
        self.assertIn('EXCLUDED', text)
        self.assertIn('GROUNDED', text)
        self.assertIn('not verified XV-15', text)
        for flags in (['--rotor-model', 'unsupported', '--prototype-ct', '.01'],
                      ['--rotor-model', 'prototype-fixed-ct', '--prototype-ct', 'nan']):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                tmpe.main(flags)


class GroundStartTests(unittest.TestCase):
    def test_initial_state_is_stationary_on_ground(self):
        state = tmpe.AircraftState()
        self.assertEqual(state.height_agl_m, 0.0)
        self.assertEqual(state.ground_velocity_ned, (0.0, 0.0, 0.0))
        self.assertEqual((state.roll, state.pitch, state.yaw), (0.0, 0.0, 0.0))

    def test_ground_start_at_nonzero_field_elevation(self):
        output = io.StringIO()
        # Field elevation and the two phase durations are independent inputs.
        with patch('builtins.input', side_effect=['', '', '', '', '500', '5', '2']) as prompts:
            with contextlib.redirect_stdout(output):
                tmpe.main(['--verbose', '--rotor-model', 'prototype-fixed-ct', '--transition-force-demo',
                           '--transition-aero', 'constants'])
        self.assertEqual(prompts.call_count, 7)
        text = output.getvalue()
        self.assertIn('helicopter-mode vertical takeoff', text)
        self.assertIn('on the ground, stationary, level, facing north', text)
        self.assertIn('Start 0.1809 m AGL', text)
        self.assertIn('Phase 2 — ILLUSTRATIVE / STOPPED AT GROUND CONTACT', text)
        self.assertIn('Ground elevation (MSL): 500.00 m', text)
        self.assertIn('Prescribed ground velocity NED: (0.00, 0.00, 0.00) m/s', text)
        self.assertIn('TAKEOFF STATUS         : AIRBORNE', text)


class CollectiveModelTests(unittest.TestCase):
    # Arbitrary algebra fixtures, never aircraft calibration data.
    def model(self, **changes):
        parameters = dict(CT_reference=.02, k_theta_per_deg=.001,
                          theta_reference_deg=4, parameter_status='illustrative',
                          source='Synthetic unit-test fixture',
                          reference_condition='Arbitrary mathematical test only',
                          pitch_bounds=dict(minimum_deg=-10, maximum_deg=20,
                                            basis='provisional-software', source='Test bounds'))
        parameters.update(changes)
        return tmpe.LinearCollectiveModel(parameters)

    def rotor(self, theta, side='left', model=None, **kwargs):
        return tmpe.calculate_proprotor(side, tmpe.Aircraft(), tmpe.Environment(),
            rotor_model='linear-collective', collective_deg=theta,
            ct_model=model or self.model(), allow_illustrative=True, **kwargs)

    def test_reference_slope_and_independent_rotors(self):
        model = self.model()
        self.assertIsNone(model.evaluate(4)['value'])
        self.assertEqual(model.evaluate(4, allow_illustrative=True)['value'], .02)
        left, right = self.rotor(4), self.rotor(6, 'right')
        self.assertAlmostEqual(right['thrust_coefficient'], .022)
        self.assertAlmostEqual(right['value'] / left['value'], 1.1)
        self.assertEqual(self.rotor(4)['value'], left['value'])
        self.assertEqual(left['experimental_validation_status'], 'NOT VALIDATED')
        self.assertIn('MATHEMATICAL TEST ONLY', left['calibration_status'])
        self.assertEqual((left['side'], right['side']), ('left', 'right'))

    def test_uncalibrated_configuration_and_fixed_model_preserved(self):
        model = tmpe.LinearCollectiveModel.load()
        row = model.evaluate(10)
        self.assertIsNone(row['value'])
        self.assertIn('CT_reference', row['reason'])
        self.assertEqual(row['calibration_status'], 'UNCALIBRATED')
        self.assertIsNone(self.rotor(10, model=model)['value'])
        aircraft = tmpe.Aircraft()
        fixed = tmpe.calculate_proprotor('left', aircraft, tmpe.Environment(), rotor_model='prototype-fixed-ct')
        self.assertAlmostEqual(fixed['value'], 28956.106644071755)

    def test_finite_inputs_bounds_and_negative_ct(self):
        for value in (None, True, '4', float('nan'), float('inf'), -11, 21):
            self.assertIsNone(self.rotor(value)['value'])
        for value in (-10, 20):
            self.assertIsNotNone(self.rotor(value)['value'])
        self.assertIsNone(self.rotor(-10, model=self.model(k_theta_per_deg=.01))['value'])
        for key in ('CT_reference', 'k_theta_per_deg', 'theta_reference_deg'):
            for value in (None, float('inf'), 'bad'):
                self.assertIsNone(self.rotor(4, model=self.model(**{key: value}))['value'])
        self.assertIsNone(self.rotor(4, model=self.model(pitch_bounds={}))['value'])
        documented = self.model(pitch_bounds=dict(minimum_deg=3, maximum_deg=5,
                                                 basis='documented', source='Synthetic limit'))
        self.assertIsNone(self.rotor(6, model=documented)['value'])

    def test_zero_and_physical_scaling(self):
        aircraft, env = tmpe.Aircraft(), tmpe.Environment()
        def evaluate():
            return tmpe.calculate_collective_proprotor('left', aircraft, env, 4, self.model(), allow_illustrative=True)
        baseline = evaluate()['value']
        env.air_density *= 2
        self.assertAlmostEqual(evaluate()['value'], 2 * baseline)
        aircraft.hover_rotor_rpm *= 2
        self.assertAlmostEqual(evaluate()['value'], 8 * baseline)
        aircraft.hover_rotor_rpm = 0
        self.assertEqual(evaluate()['value'], 0)
        self.assertEqual(self.rotor(4, model=self.model(CT_reference=0))['value'], 0)
        env.air_density = -1
        self.assertIsNone(evaluate()['value'])

    def test_configuration_file_errors_and_loading(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'model.json'
            self.assertIsNone(tmpe.LinearCollectiveModel.load(path).evaluate(4)['value'])
            path.write_text('{')
            self.assertIsNone(tmpe.LinearCollectiveModel.load(path).evaluate(4)['value'])
            import json
            path.write_text(json.dumps(self.model().parameters))
            self.assertEqual(tmpe.LinearCollectiveModel.load(path).evaluate(4, allow_illustrative=True)['value'], .02)

    def test_replacement_interface(self):
        class MeasuredCurveAdapter:
            def evaluate(self, theta, *, allow_illustrative=False):
                return dict(value=.03, status='CALCULATED', reason='Synthetic adapter',
                            calibration_status='TEST', experimental_validation_status='NOT VALIDATED')
        row = self.rotor(4, model=MeasuredCurveAdapter())
        self.assertEqual(row['thrust_coefficient'], .03)
        self.assertAlmostEqual(row['value'], self.rotor(4)['value'] * 1.5)


class CollectiveCLITests(unittest.TestCase):
    fixture = Path(__file__).parent / 'fixtures' / 'collective_illustrative.json'

    def run_cli(self, pitches, extra=None):
        output = io.StringIO()
        flags = ['--rotor-model', 'prototype-collective', '--transition-strict'] + (extra or [])
        with patch('builtins.input', side_effect=[''] * 5 + (['n'] if not extra else []) + pitches + ['5', '2']) as prompts:
            with patch.object(tmpe, 'calculate_collective_proprotor', wraps=tmpe.calculate_collective_proprotor) as calculation:
                with patch.object(tmpe, 'simulate_takeoff', wraps=tmpe.simulate_takeoff) as simulation:
                    with contextlib.redirect_stdout(output):
                        tmpe.main(['--rotor-model', 'prototype-fixed-ct'] + flags)
        return output.getvalue(), prompts, calculation, simulation

    def test_cli_prompts_dispatch_and_motion(self):
        flags = ['--collective-config', str(self.fixture), '--allow-illustrative-collective']
        low, prompts, calls, _ = self.run_cli(['4', '4'], flags)
        high, _, high_calls, _ = self.run_cli(['6', '6'], flags)
        self.assertIn('Pilot left collective pitch', prompts.call_args_list[5].args[0])
        self.assertIn('Pilot right collective pitch', prompts.call_args_list[6].args[0])
        self.assertEqual({call.args[0] for call in calls.call_args_list}, {'left', 'right'})
        self.assertTrue(all(call.args[3] == 4 for call in calls.call_args_list))
        self.assertTrue(all(call.args[3] == 6 for call in high_calls.call_args_list))
        self.assertIn('CT = 0.009', low)
        self.assertIn('CT = 0.011', high)
        self.assertIn('TAKEOFF STATUS         : GROUNDED', low)
        self.assertIn('TAKEOFF STATUS         : AIRBORNE', high)
        self.assertIn('experimental validation: NOT VALIDATED', high)
        self.assertIn('MATHEMATICAL TEST ONLY', high)
        asymmetric, _, _, _ = self.run_cli(['4', '6'], flags)
        self.assertIn('Left rotor thrust: 25,549.51 N — ILLUSTRATIVE', asymmetric)
        self.assertIn('Right rotor thrust: 31,227.17 N — ILLUSTRATIVE', asymmetric)
        self.assertIn('Total rotor thrust: 56,776.68 N — ILLUSTRATIVE', asymmetric)
        self.assertNotIn(str(self.fixture), asymmetric)

    def test_per_side_ct_and_analytic_trajectory(self):
        model = tmpe.LinearCollectiveModel.load(self.fixture)
        aircraft, env = tmpe.Aircraft(), tmpe.Environment()
        result = tmpe.simulate_takeoff(aircraft, env, duration_s=2,
            rotor_model='prototype-collective', collective_deg={'left': 5, 'right': 7},
            ct_model=model, allow_illustrative=True)
        self.assertAlmostEqual(result['left']['thrust_coefficient'], .010)
        self.assertAlmostEqual(result['right']['thrust_coefficient'], .012)
        self.assertAlmostEqual(result['right']['value'] / result['left']['value'], 1.2)
        acceleration = result['balance']['net_vertical_force_n'] / result['takeoff_mass_kg']
        self.assertGreater(acceleration, 0)
        self.assertAlmostEqual(result['motion']['height_agl_m'], .5 * acceleration * 2**2)
        self.assertFalse(aircraft.diagnostics['prototype_thrust_coefficient']['used'])

    def test_missing_data_and_illustrative_opt_in(self):
        text, _, _, _ = self.run_cli(['4', '6'])
        for name in ('CT_reference', 'k_theta_per_deg', 'theta_reference_deg', 'reference_condition'):
            self.assertIn(name, text)
        self.assertIn('takeoff not simulated', text)
        self.assertNotIn('CT = 0.0102', text)
        denied, _, _, _ = self.run_cli(['4', '6'], ['--collective-config', str(self.fixture)])
        self.assertIn('Illustrative parameters require explicit', denied)
        self.assertIn('takeoff not simulated', denied)

    def test_reject_inputs_and_reprompt(self):
        flags = ['--collective-config', str(self.fixture), '--allow-illustrative-collective']
        text, prompts, calls, _ = self.run_cli(['nan', 'inf', '21', '4', '6'], flags)
        self.assertIn('finite number', text)
        self.assertIn('outside provisional-software bounds', text)
        self.assertEqual(prompts.call_count, 12)
        self.assertEqual({call.args[3] for call in calls.call_args_list}, {4, 6})

    def test_invalid_option_combinations(self):
        for flags in (['--rotor-model', 'prototype-fixed-ct', '--collective-config', str(self.fixture)],
                      ['--rotor-model', 'prototype-fixed-ct', '--allow-illustrative-collective'],
                      ['--rotor-model', 'prototype-collective', '--prototype-ct', '.01']):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                tmpe.main(flags)


class DefaultCollectiveTests(unittest.TestCase):
    def run_default(self, collective_answers, phase2_answers, flight_duration='2', airflow_answers=('',),
                    pitch_answers=('',), start_answers=('',), extra=()):
        output = io.StringIO()
        answers = ([''] * 5 + collective_answers + ['5', flight_duration] + phase2_answers +
                   ['', *airflow_answers, *pitch_answers, *start_answers])
        with tempfile.TemporaryDirectory() as directory:
            audit = Path(directory) / 'audit.csv'
            with patch('builtins.input', side_effect=answers) as prompts, contextlib.redirect_stdout(output):
                tmpe.main(['--transition-audit', str(audit), *extra])
            with audit.open(newline='') as stream:
                rows = list(csv.DictReader(stream))
        return output.getvalue(), prompts, rows

    def test_normal_execution_opt_in_and_pitch_validation(self):
        text, prompts, rows = self.run_default(['maybe', 'yes', 'nan', 'inf', '21', '6', '6'],
                                               ['maybe', 'No'], flight_duration='.5',
                                               extra=('--transition-aero', 'constants'))
        self.assertIn('Enable illustrative collective testing?', prompts.call_args_list[5].args[0])
        self.assertEqual([call.args[0] for call in prompts.call_args_list[-6:-4]],
                         ['Use strict physics for Phase 2? [y/n]: '] * 2)
        self.assertIn('Phase 2 body rate mode', prompts.call_args_list[-4].args[0])
        self.assertIn('calculate/skip', prompts.call_args_list[-3].args[0])
        self.assertIn('pitch mode', prompts.call_args_list[-2].args[0].lower())
        self.assertIn('inherit/enter', prompts.call_args_list[-1].args[0])
        self.assertEqual(text.count('Please answer yes or no.'), 2)
        self.assertIn('Rotor model — prototype-collective', text)
        self.assertIn('finite number', text)
        self.assertIn('outside provisional-software bounds', text)
        self.assertIn('Interactive Phase 2 prompt (No)', text)
        self.assertEqual(text.count('PHASE 1 — HELICOPTER TAKEOFF'), 1)
        _, conversion = text.split('NACELLE CONVERSION — PRESCRIBED SCHEDULE', 1)
        conversion, _ = conversion.split('PHASE 2 — FORWARD FLIGHT', 1)
        self.assertEqual([line.split() for line in conversion.splitlines() if line.lstrip()[:1].isdigit()],
                         [['0', '90', '90'], ['6', '45', '45'], ['12', '0', '0']])
        self.assertIn('Phase 2 — ILLUSTRATIVE / COMPLETED', text)
        self.assertIn('Forward-flight elapsed — 0.5 / 0.5 s', text)
        _, checkpoints = text.split('PHASE 2 CHECKPOINTS', 1)
        self.assertIn('Flight time (s)', checkpoints)
        self.assertIn('Total run (s)', checkpoints)
        self.assertIn('Axes advanced — forward and vertical (up)', text)
        self.assertRegex(text, r'(?im)^Force model — .*wing')
        self.assertNotIn('STRICT-MODE GATE', text)
        self.assertNotIn('Phase 1 handoff — AIRBORNE | ILLUSTRATIVE / SOFTWARE FIXTURE', text)
        first, *_, final = rows
        self.assertEqual(first['phase2_mode_source'], 'Interactive Phase 2 prompt (No)')
        self.assertEqual(first['body_velocity_mode'], 'CALCULATE')
        self.assertEqual(first['pitch_mode'], 'OFF')
        self.assertEqual(first['body_rates_status'], 'ASSUMED')
        self.assertEqual(tuple(float(first[f'body_{axis}_rad_s']) for axis in 'pqr'), (0, 0, 0))
        self.assertEqual(first['phase2_start_height_source'], 'PHASE 1 RETAINED STATE')
        self.assertEqual(first['phase2_start_velocity_source'], 'PHASE 1 RETAINED STATE')
        self.assertEqual(first['phase2_start_nacelle_source'], 'PRESCRIBED CONVERSION TARGET')
        self.assertEqual(first['phase1_handoff_model_status'], 'ILLUSTRATIVE / SOFTWARE FIXTURE')
        self.assertEqual(first['phase2_start_acceptance_status'], 'ACCEPTED')
        self.assertEqual((float(first['phase2_time_s']), float(first['simulation_time_s'])), (0, 17))
        self.assertEqual(first['trajectory_status'], 'PHASE 1 RETAINED STATE')
        self.assertEqual(first['state_update_status'], 'PLANAR CONSTANT-ACCELERATION DEMONSTRATION')
        self.assertEqual(first['height_agl_m'], first['phase1_handoff_height_agl_m'])
        self.assertEqual(first['vertical_velocity_mps'], first['phase1_handoff_up_mps'])
        self.assertEqual(float(first['phase1_handoff_left_nacelle_deg']), 90)
        self.assertEqual({(float(row['left_nacelle_deg']), float(row['right_nacelle_deg'])) for row in rows}, {(0, 0)})
        for side in ('left', 'right'):
            self.assertAlmostEqual(float(first[f'{side}_thrust_coefficient']), .011)
            self.assertEqual(final[f'{side}_rotor_h_n'], '')
            self.assertEqual(final[f'{side}_rotor_y_n'], '')
        for load in ('Left rotor T — HELD', 'Left rotor H — UNAVAILABLE', 'Wing lift — ILLUSTRATIVE',
                     'Weight — CALCULATED from ASSUMED', 'Complete fuselage loads — UNAVAILABLE'):
            self.assertIn(load, final['phase2_force_inputs'])
            self.assertNotIn(load, text)
        for assumption in ('CT_reference = 0.009', 'k_theta_per_deg = 0.001', 'theta_reference_deg = 4',
                           'Wing download, ground effect, rotor interference', 'constant CL = 0.50, CD = 0.08'):
            self.assertIn(assumption, final['phase2_assumptions'])
        self.assertNotIn('Phase 2 assumptions', text)
        self.assertEqual(final['trajectory_status'], 'ILLUSTRATIVE / SOFTWARE-TEST ONLY')
        self.assertEqual(final['aircraft_transition_status'], 'UNAVAILABLE')
        self.assertIn('SOFTWARE TEST', final['aero_coefficient_source'])
        self.assertEqual(final['aero_validation'], 'UNVALIDATED')

    def test_interactive_demo_defaults_to_nasa_coefficients(self):
        output, _, rows = self.run_default(['yes', '6', '6'], ['no'], '.1')
        row, = rows
        self.assertEqual(row['aero_selected_model'], 'nasa')
        self.assertEqual(row['cl'], '')
        self.assertEqual(row['cd'], '')
        self.assertIn('NASA CR-166536 Appendix B wing-pylon lookup', output)
        self.assertIn('CL/CD lookup — NOT QUERIED', output)

    def test_decline_preserves_unavailable_aircraft_model(self):
        for answer in ('no', ''):
            text, prompts, rows = self.run_default([answer, '4', '6'], ['n'])
            self.assertEqual(prompts.call_count, 15)
            self.assertIn('Rotor model — prototype-collective', text)
            for name in ('CT_reference', 'k_theta_per_deg', 'theta_reference_deg', 'reference_condition'):
                self.assertIn(name, text)
            self.assertIn('TAKEOFF STATUS         : UNAVAILABLE', text)
            self.assertIn('takeoff not simulated', text)
            self.assertNotIn('CT = 0.0102', text)
            self.assertIn('Phase 2 — ILLUSTRATIVE / BLOCKED', text)
            self.assertNotIn('STRICT-MODE GATE', text)
            row, = rows
            self.assertEqual(row['phase2_motion_mode'], 'NOT ADVANCED')

    def test_interactive_body_velocity_skip_accepts_case_insensitive_choice(self):
        output, prompts, rows = self.run_default(['yes', '6', '6'], ['no'], '.1', ('unknown', 'SKIP'))
        self.assertTrue(all('calculate/skip' in call.args[0] for call in prompts.call_args_list[-4:-2]))
        self.assertIn('SKIP', output)
        self.assertEqual({row['body_velocity_mode'] for row in rows}, {'SKIP'})
        self.assertEqual({row['body_velocity_status'] for row in rows}, {'UNAVAILABLE'})

    def test_interactive_pitch_mode_reprompts_and_applies_fixed_test_value(self):
        output, prompts, rows = self.run_default(
            ['yes', '6', '6'], ['no'], '.1', pitch_answers=('unknown', 'FIXED-TEST', '6'),
        )
        self.assertTrue(all('pitch mode' in call.args[0].lower() for call in prompts.call_args_list[-4:-2]))
        self.assertIn('FIXED TEST VALUE', output)
        self.assertEqual({row['pitch_mode'] for row in rows}, {'FIXED TEST VALUE'})
        self.assertEqual({float(row['pitch_attitude_deg']) for row in rows}, {6})

    def test_fixture_resolves_independently_of_working_directory(self):
        import os
        with tempfile.TemporaryDirectory() as directory:
            previous = Path.cwd()
            try:
                os.chdir(directory)
                text, prompts, rows = self.run_default(['y', '6', '6'], ['Yes'])
            finally:
                os.chdir(previous)
        self.assertEqual(prompts.call_count, 15)
        self.assertIn('Interactive Phase 2 prompt (Yes)', text)
        self.assertIn('Phase 1 elapsed: 5 / 5 s', text)
        self.assertEqual(text.count('PHASE 1 — HELICOPTER TAKEOFF'), 1)
        self.assertLess(text.index('NACELLE CONVERSION — PRESCRIBED SCHEDULE'), text.index('PHASE 2 — FORWARD FLIGHT'))
        self.assertIn('Retained state — 9.809 m AGL', text)
        self.assertIn('Phase 1 trajectory — ILLUSTRATIVE / SOFTWARE FIXTURE', text)
        self.assertIn('Phase 2 — STRICT / BLOCKED', text)
        self.assertIn('Forward-flight elapsed — 0 / 2 s', text)
        self.assertIn('Explicit Phase 2 start required', text)
        row, = rows
        self.assertEqual(row['phase2_mode_source'], 'Interactive Phase 2 prompt (Yes)')
        self.assertEqual(row['phase2_requested_mode'], 'STRICT PHYSICS')
        self.assertEqual(row['phase2_motion_mode'], 'NOT ADVANCED')
        self.assertEqual(row['phase2_start_acceptance_status'], 'REJECTED')
        self.assertEqual(row['phase2_time_s'], '')
        self.assertEqual(float(row['simulation_time_s']), 17)
        self.assertIn('Axes advanced — none', text)
        _, gate = text.split('STRICT-MODE GATE\n', 1)
        gate, _ = gate.split('\n\n', 1)
        reason, = gate.splitlines()
        self.assertIn(row['first_force_blocker'], reason)

    def test_vertical_handoff_can_retry_with_an_interactively_prescribed_state(self):
        text, prompts, rows = self.run_default(
            ['yes', '15', '15'], ['yes'], '.1', pitch_answers=('nasa-trim',),
            start_answers=('inherit', 'state', '20', '25:0:0'), extra=('--transition-end', '75:75'),
        )
        self.assertIn('inapplicable to vertically dominated air-relative motion', text)
        self.assertIn('state/pitch/stop', prompts.call_args_list[-3].args[0])
        row, = rows
        self.assertEqual(row['phase2_start_acceptance_status'], 'ACCEPTED')
        self.assertEqual(float(row['height_agl_m']), 20)
        self.assertEqual(float(row['forward_velocity_mps']), 25)
        self.assertEqual(row['phase2_start_height_source'], 'USER-PRESCRIBED')
        self.assertEqual(row['phase2_start_velocity_source'], 'USER-PRESCRIBED')
        self.assertEqual(row['pitch_attitude_status'], tmpe.NASA_TRIM_PITCH_STATUS)


class TransitionTests(unittest.TestCase):
    def takeoff(self, **options):
        return tmpe.simulate_takeoff(tmpe.Aircraft(), tmpe.Environment(),
                                     rotor_model='prototype-fixed-ct', **options)

    def test_cardinal_angles_and_individual_vector_magnitudes(self):
        result = self.takeoff()
        result['right_proprotor_thrust_n'] *= 2  # Unequal synthetic thrust fixture.
        transition = tmpe.sample_nacelle_transition(result, [(90, 90), (0, 0), (45, 45), (90, 0)])
        total = result['left_proprotor_thrust_n'] + result['right_proprotor_thrust_n']
        vertical, horizontal, diagonal, mixed = transition['samples']
        self.assertAlmostEqual(vertical['forward_rotor_force_n'], 0)
        self.assertAlmostEqual(vertical['upward_rotor_force_n'], total)
        self.assertAlmostEqual(horizontal['forward_rotor_force_n'], total)
        self.assertAlmostEqual(horizontal['upward_rotor_force_n'], 0)
        self.assertAlmostEqual(diagonal['forward_rotor_force_n'], total / math.sqrt(2))
        self.assertAlmostEqual(diagonal['upward_rotor_force_n'], total / math.sqrt(2))
        self.assertAlmostEqual(mixed['upward_rotor_force_n'], result['left_proprotor_thrust_n'])
        self.assertAlmostEqual(mixed['forward_rotor_force_n'], result['right_proprotor_thrust_n'])
        for row in transition['samples']:
            for side in ('left', 'right'):
                self.assertAlmostEqual(math.hypot(*row[side + '_force_body_n']),
                                       result[side + '_proprotor_thrust_n'])
        # Nonparallel rotors need not sum to the sum of thrust magnitudes.
        self.assertLess(math.hypot(mixed['forward_rotor_force_n'], mixed['upward_rotor_force_n']), total)

    def test_handoff_and_five_second_regression(self):
        import copy
        result = self.takeoff()
        before = copy.deepcopy(result)
        transition = tmpe.sample_nacelle_transition(result, [(45, 30)])
        state = transition['starting_state']
        self.assertEqual(result, before)
        self.assertEqual(state, transition['final_state'])
        self.assertEqual(state.height_agl_m, result['motion']['height_agl_m'])
        self.assertEqual(state.vertical_velocity_mps, result['motion']['vertical_velocity_mps'])
        self.assertEqual(state.elapsed_s, 5)
        for side in ('left', 'right'):
            self.assertEqual(getattr(state, side + '_proprotor_thrust_n'), result[side]['value'])
            self.assertEqual(getattr(state, side + '_nacelle_angle_deg'), 90)
        self.assertAlmostEqual(state.height_agl_m, .1808899003581349)
        self.assertAlmostEqual(state.vertical_velocity_mps, 2 * .1808899003581349 / 5)
        self.assertEqual(state.forward_velocity_mps, 0)
        self.assertEqual(state.forward_distance_m, 0)
        self.assertEqual(transition['trajectory_status'], 'BLOCKED')

    def test_validation_missing_thrust_and_net_force_interface(self):
        for angle in (-1, 91, float('nan'), float('inf'), True, '45'):
            with self.assertRaises(ValueError):
                tmpe.sample_nacelle_transition(self.takeoff(), [(angle, 90)])
        result = self.takeoff()
        result['left_proprotor_thrust_n'] = None
        row = tmpe.sample_nacelle_transition(result, [(45, 0)])['samples'][0]
        self.assertIsNone(row['upward_rotor_force_n'])
        self.assertIsNone(row['forward_rotor_force_n'])
        self.assertEqual(row['wing_lift_status'], 'UNAVAILABLE')
        self.assertEqual(row['drag_status'], 'UNAVAILABLE')
        self.assertEqual(tmpe.planar_force_balance(2, 10, -4),
                         dict(forward_acceleration_mps2=5, vertical_acceleration_mps2=-2))
        self.assertIsNone(tmpe.planar_force_balance(2)['vertical_acceleration_mps2'])
        self.assertIsNone(tmpe.planar_force_balance(None, 10, -4)['forward_acceleration_mps2'])
        for mass in (0, -1, float('nan')):
            with self.assertRaises(ValueError):
                tmpe.planar_force_balance(mass, 10, -4)

    def test_formatted_report_preserves_values_and_state(self):
        import copy
        takeoff = self.takeoff()
        result = tmpe.sample_nacelle_transition(takeoff, [(90, 90), (45, 45), (0, 0)])
        before = copy.deepcopy(result)
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            tmpe.report_transition(result)
        text = output.getvalue()
        self.assertEqual(result, before)
        self.assertNotIn('TransitionState(', text)
        self.assertEqual(text.count('--- Model limitations ---'), 1)
        self.assertEqual(text.count('--- Transition configuration ---'), 3)
        for angle in (90, 45, 0):
            self.assertIn(f'{"LEFT NACELLE ANGLE":<23}: {angle:.2f}°', text)
            self.assertIn(f'{"RIGHT NACELLE ANGLE":<23}: {angle:.2f}°', text)
        for label, value, unit in (
            ('STARTING ALTITUDE', takeoff['motion']['height_agl_m'], 'm'),
            ('STARTING VERTICAL SPEED', takeoff['motion']['vertical_velocity_mps'], 'm/s'),
            ('STARTING FORWARD SPEED', 0, 'm/s'),
            ('ELAPSED SIMULATION TIME', takeoff['elapsed_s'], 's'),
        ):
            self.assertIn(f'{label:<23}: {value:.2f} {unit}', text)
        for sample in result['samples']:
            self.assertIn(f'{"TOTAL UPWARD THRUST":<23}: {sample["upward_rotor_force_n"]:.2f} N', text)
            self.assertIn(f'{"TOTAL FORWARD THRUST":<23}: {sample["forward_rotor_force_n"]:.2f} N', text)
        for label in ('WING LIFT', 'AERODYNAMIC DRAG', 'NET FORWARD FORCE',
                      'NET VERTICAL FORCE', 'FORWARD ACCELERATION', 'VERTICAL ACCELERATION'):
            self.assertEqual(text.count(f'{label:<23}: UNAVAILABLE'), 3)
        self.assertEqual(text.count(f'{"SIMULATED TIME":<23}: 5.00 s'), 3)
        self.assertEqual(text.count(f'{"TRAJECTORY":<23}: NOT SIMULATED'), 3)

    def test_cli_reporting_and_invalid_schedule(self):
        output = io.StringIO()
        with patch('builtins.input', side_effect=[''] * 5 + ['5', '2']), contextlib.redirect_stdout(output):
            tmpe.main(['--rotor-model', 'prototype-fixed-ct', '--transition-strict',
                       '--nacelle-schedule', '90:90', '45:30', '0:0'])
        text = output.getvalue()
        self.assertLess(text.index('PHASE 1 — HELICOPTER TAKEOFF'), text.index('OPTIONAL NACELLE GEOMETRY SAMPLES'))
        self.assertLess(text.index('Phase 1 elapsed'), text.index('OPTIONAL NACELLE GEOMETRY SAMPLES'))
        self.assertIn('LEFT NACELLE ANGLE     : 45.00°', text)
        self.assertIn('RIGHT NACELLE ANGLE    : 30.00°', text)
        self.assertIn('optional angle samples advance neither time nor motion', text)
        self.assertIn('unavailable, not zero', text)
        for value in ('91:0', 'nan:45', '45', '45:30:0', 'bad:0'):
            with contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                tmpe.main(['--nacelle-schedule', value])


class NASAFlowTransitionTests(unittest.TestCase):
    def setUp(self):
        self.aircraft = tmpe.Aircraft()
        self.environment = tmpe.Environment(windspeed=5, winddirection=0)
        self.takeoff = tmpe.simulate_takeoff(self.aircraft, self.environment, 1, .1,
                                             rotor_model='prototype-fixed-ct')
        self.polar = tmpe.XV15WingPylonPolar.load((0, 0))

    def transition(self, **kwargs):
        return tmpe.simulate_transition(self.takeoff, self.aircraft, self.environment,
                                        self.polar, .2, .1, (90, 90), **kwargs)

    def test_crosswind_flow_and_accepted_rpm_are_audited_with_force_blockers(self):
        self.takeoff['motion']['vertical_velocity_mps'] = 1
        self.environment.windspeed = math.hypot(5, 4)
        self.environment.winddirection = math.degrees(math.atan2(4, 5))
        result = self.transition(pitch_attitude_deg=10)
        self.assertEqual(result['elapsed_s'], 0)
        self.assertIn('left rotor force coefficient C_RFL', result['first_blocker'])
        self.assertEqual(len(result['rows']), 1)
        first = result['rows'][0]
        pitch = math.radians(10)
        u = 5 * math.cos(pitch) + math.sin(pitch)
        w = 5 * math.sin(pitch) - math.cos(pitch)
        omega = 565 * math.tau / 60
        phi = math.radians(1)
        sound_speed = math.sqrt(1.4 * 287.05 * (self.environment.temperature + 273.15))
        tip_speed = omega * 3.81
        for key, expected in (('wind_east_mps', -4), ('body_u_mps', u),
                              ('body_v_mps', 4), ('body_w_mps', w),
                              ('body_p_rad_s', 0), ('body_q_rad_s', 0), ('body_r_rad_s', 0),
                              ('rotor_radius_m', 3.81)):
            self.assertAlmostEqual(first[key], expected)
        self.assertIsNone(first['net_forward_n'])
        for key in ('lxh_m', 'lyh_m', 'lzh_m'):
            self.assertIsNone(first[key])
        for side in ('left', 'right'):
            self.assertEqual(first[f'{side}_rotor_rpm'], 565)
            self.assertAlmostEqual(first[f'{side}_rotor_omega_rad_s'], omega)
            self.assertAlmostEqual(first[f'{side}_rotor_omega_effective_rad_s'], omega)
            self.assertAlmostEqual(first[f'{side}_rotor_tip_mach'], (tip_speed + math.hypot(5, 4, 1)) / sound_speed)
            self.assertAlmostEqual(first[f'{side}_in_plane_dn_n'], 1.225 * math.pi * 3.81**2 * tip_speed**2)
            self.assertIn('ILLUSTRATIVE', first[f'{side}_in_plane_cr166536_ct_status'])
            self.assertGreater(first[f'{side}_in_plane_q6_n'], 0)
            self.assertGreater(first[f'{side}_in_plane_profile_drag_factor'], 0)
            self.assertIn('NASA CR-166536 p. B-17', first[f'{side}_in_plane_blade_lift_a0_source'])
            self.assertEqual(first[f'{side}_in_plane_tip_loss_factor'], .97)
            self.assertIn('CR-166536 p. B-17', first[f'{side}_in_plane_tip_loss_factor_source'])
            self.assertAlmostEqual(first[f'{side}_hub_u_mast_mps'], u)
            signed_lateral = -4 if side == 'left' else 4
            v_mast = signed_lateral * math.cos(phi) + w * math.sin(phi)
            w_mast = -signed_lateral * math.sin(phi) + w * math.cos(phi)
            self.assertAlmostEqual(first[f'{side}_hub_v_mast_mps'], v_mast)
            self.assertAlmostEqual(first[f'{side}_hub_w_mast_mps'], w_mast)
            self.assertAlmostEqual(first[f'mu_{side}'], math.hypot(u, v_mast) / (omega * 3.81))
            self.assertEqual(first[f'{side}_rotor_t_n'], self.takeoff[f'{side}_proprotor_thrust_n'])
            self.assertIsNone(first[f'{side}_rotor_h_n'])
            self.assertIsNone(first[f'{side}_rotor_y_n'])
            self.assertIsNone(first[f'c_rf_{side}'])
            self.assertAlmostEqual(first[f'{side}_rotor_body_down_axial_contribution_n'],
                                   -first[f'{side}_rotor_t_n'] * math.cos(phi))
            self.assertIn(f'{side} rotor force coefficient', result['reason'])
            self.assertIn('H, Y', first[f'{side}_force_coefficient_reason'])

        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
            audit_path = Path(folder) / 'audit.csv'
            tmpe.report_timed_transition(result, audit_path)
            with audit_path.open(newline='') as stream:
                row = next(csv.DictReader(stream))
        self.assertIn('CALCULATED', row['body_u_status'])
        self.assertIn('CALCULATED', row['body_v_status'])
        self.assertIn('ASSUMED', row['body_rates_status'])
        self.assertIn('UNAVAILABLE', row['hub_geometry_status'])
        self.assertEqual(row['left_rotor_rpm_status'], 'XML-SOURCED / HELD FIXED')
        self.assertIn('rotor.xml', row['left_rotor_rpm_source'])
        self.assertAlmostEqual(float(row['mu_left']), first['mu_left'], delta=1e-5)

        eastbound = self.transition(pitch_attitude_deg=10, heading_deg=90)['rows'][0]
        self.assertAlmostEqual(eastbound['air_forward_mps'], 4)
        self.assertAlmostEqual(eastbound['body_u_mps'], 4 * math.cos(pitch) + math.sin(pitch))
        self.assertAlmostEqual(eastbound['body_w_mps'], 4 * math.sin(pitch) - math.cos(pitch))

    def test_calculated_body_velocity_audits_aircraft_wind_and_air_vectors_separately(self):
        self.environment.winddirection = 180
        result = self.transition(
            prescribed_velocity_mps=(12, 3, 2), prescribed_start_height_m=20,
            heading_deg=90, pitch_attitude_deg=30, roll_attitude_deg=30,
            body_velocity_mode='calculate',
        )
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
            audit_path = Path(folder) / 'calculate.csv'
            tmpe.report_timed_transition(result, audit_path)
            with audit_path.open(newline='') as stream:
                first = next(csv.DictReader(stream))
        self.assertEqual(first['body_velocity_mode'], 'CALCULATE')
        self.assertEqual(first['body_velocity_status'], 'CALCULATED')
        for vector, components in (
            ((12, 3, -2), ('forward_velocity_mps', 'lateral_velocity_mps', 'down_velocity_mps')),
            ((0, -5, 0), ('wind_forward_mps', 'wind_cross_plane_mps', 'wind_down_mps')),
            ((12, 8, -2), ('air_forward_mps', 'air_lateral_mps', 'air_down_mps')),
            ((1 + 6 * math.sqrt(3), 3 + 3.5 * math.sqrt(3), 3 * math.sqrt(3) - 5.5),
             ('body_u_mps', 'body_v_mps', 'body_w_mps')),
        ):
            for value, key in zip(vector, components):
                self.assertAlmostEqual(float(first[key]), value, msg=key)
        self.assertIn('CR-166536', first['body_velocity_reference'])
        self.assertIn('forward', first['body_velocity_input_axes'].lower())
        self.assertIn('down', first['body_velocity_axes'].lower())
        self.assertIn('m/s', first['body_velocity_units'])
        self.assertTrue(first['body_velocity_assumptions'])

    def test_skipping_body_velocity_preserves_kinematics_and_blanks_rotor_flow_reports(self):
        result = self.transition(
            prescribed_velocity_mps=(12, 3, 2), prescribed_start_height_m=20,
            pitch_attitude_deg=10, body_velocity_mode='skip',
        )
        self.assertEqual(result['status'], 'PRESCRIBED')
        self.assertEqual(result['elapsed_s'], .2)
        self.assertAlmostEqual(result['final_state'].forward_distance_m, 2.4)
        self.assertAlmostEqual(result['final_state'].lateral_distance_m, .6)
        self.assertAlmostEqual(result['final_state'].height_agl_m, 20.4)
        for row in result['rows']:
            self.assertEqual(row['body_velocity_mode'], 'SKIP')
            self.assertEqual(row['body_velocity_status'], 'UNAVAILABLE')
            self.assertEqual(row['body_velocity_reason'],
                             'body-axis air-relative velocity calculation disabled by user.')
            for axis in 'uvw':
                self.assertIsNone(row[f'body_{axis}_mps'])
                self.assertEqual(row[f'body_{axis}_status'], 'UNAVAILABLE')
            self.assertIsNone(row['wing_alpha_rad'])
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
            audit_path = Path(folder) / 'skip.csv'
            tmpe.report_timed_transition(result, audit_path)
            with (Path(folder) / 'skip_reports' / 'stage2_rotors.csv').open(newline='') as stream:
                rotor_rows = list(csv.DictReader(stream))
        self.assertEqual(len(rotor_rows), 2 * len(result['rows']))
        for row in rotor_rows:
            for value_key, status_key in (
                ('advance_ratio', 'advance_ratio_status'), ('axial_inflow_ratio', 'axial_inflow_ratio_status'),
                ('wind_azimuth_rad', 'wind_azimuth_status'), ('induced_inflow_ratio', 'induced_inflow_value_status'),
                ('mast_h_n', 'mast_h_status'), ('mast_y_n', 'mast_y_status'),
            ):
                self.assertEqual(row[value_key], '', msg=value_key)
                self.assertEqual(row[status_key], 'UNAVAILABLE', msg=status_key)

    def test_skip_blocks_strict_advancement_and_only_demos_that_need_body_airflow(self):
        start = dict(initial_velocity_mps=(12, 0, 0), prescribed_start_height_m=20,
                     pitch_attitude_deg=10, body_velocity_mode='skip')
        strict = self.transition(force_demonstration=False, **start)
        self.assertEqual(strict['status'], 'UNAVAILABLE')
        self.assertEqual(strict['elapsed_s'], 0)
        self.assertEqual(strict['force_advanced_axes'], ())
        self.assertIn('Force-based advancement is blocked', strict['reason'])
        self.assertEqual(strict['first_blocker'], 'body-axis air-relative velocity calculation disabled by user.')
        self.assertIsNone(strict['rows'][0]['net_up_n'])

        preflight = self.transition(force_demonstration=False, body_velocity_mode='skip')['preflight_audit']
        self.assertEqual(preflight['body_velocity_status'], 'UNAVAILABLE')
        self.assertIsNone(preflight['left_in_plane_lambda_zero'])
        self.assertEqual(preflight['left_in_plane_lambda_zero_status'], 'UNAVAILABLE')

        nasa_demo = self.transition(force_demonstration=True, illustrative_rotor_flow=True, **start)
        self.assertEqual(nasa_demo['elapsed_s'], 0)
        nasa_row, = nasa_demo['rows']
        for side in ('left', 'right'):
            for axis in 'hy':
                self.assertIsNone(nasa_row[f'{side}_rotor_{axis}_n'])
                self.assertEqual(nasa_row[f'{side}_rotor_{axis}_status'], 'UNAVAILABLE')

        planar_demo = tmpe.simulate_transition(
            self.takeoff, self.aircraft, self.environment, None, .2, .1, (90, 90),
            force_demonstration=True, **start,
        )
        self.assertEqual(planar_demo['status'], 'CALCULATED')
        self.assertEqual(planar_demo['elapsed_s'], .2)
        self.assertEqual(planar_demo['force_advanced_axes'], ('forward', 'vertical'))
        self.assertIsNotNone(planar_demo['rows'][0]['lift_n'])
        self.assertIsNone(planar_demo['rows'][0]['body_u_mps'])

    def test_missing_pitch_leaves_projected_velocity_and_advance_ratio_blank(self):
        transition = self.transition()
        first = transition['rows'][0]
        for key in ('pitch_attitude_deg', 'body_u_mps', 'body_w_mps', 'mu_left', 'mu_right'):
            self.assertIsNone(first[key])
        self.assertEqual(first['body_v_mps'], 0)
        self.assertIn('--transition-pitch-deg', first['aero_reason'])
        self.assertEqual(transition['first_blocker'], 'Phase 2 pitch attitude (--transition-pitch-deg)')
        self.assertEqual(first['phase2_motion_mode'], 'NOT ADVANCED')
        self.assertEqual(first['trajectory_status'], 'PHASE 1 RETAINED STATE')

    def test_phase2_equations_recalculate_each_rotor_and_report_new_missing_input(self):
        seen = []
        blade_state = tmpe.XV15InPlaneState(
            source='Synthetic per-step equation test', lift_slope_per_rad=5,
            cs0=0, cs1=0, cs2=.4, cc1=0, cc2=0, profile_drag_factor=.05, h_lambda_coefficient=.25,
            inflow_distribution=2, coning_rad=0, longitudinal_flap_rad=.1,
            lateral_cyclic_mast_rad=0, longitudinal_cyclic_mast_rad=0,
            tip_loss_factor=.9, ground_effect_factor=.8, washout=.25, side_by_side_factor=.05, tandem_factor=0,
        )

        def rotor_inputs(state, _environment):
            step = len(seen)
            seen.append((state.left_nacelle_angle_deg, state.right_nacelle_angle_deg))
            left = tmpe.replace(blade_state, induced_inflow=None if step == 2 else .08 + .01 * step,
                                lateral_flap_rad=.3 + .05 * step, h_inflow_c1_per_rotor=.2)
            right = tmpe.replace(blade_state, induced_inflow=.1 + .01 * step,
                                 lateral_flap_rad=None if step == 1 else .4,
                                 h_inflow_c1_per_rotor=.3 if step < 2 else None)
            return tmpe.XV15RotorInputs(
                'Synthetic rotor input fixture', body_velocity_mps=(12 + step, 0, -1),
                body_rates_rad_s=(0, 0, 0), lateral_mast_tilt_deg=0,
                left=tmpe.XV15RotorOperatingPoint(565, 123, 999, -999, in_plane_state=left),
                right=tmpe.XV15RotorOperatingPoint(565, 123, 999, -999, in_plane_state=right),
            )

        start = dict(
            prescribed_start_angles_deg=(80, 70), prescribed_velocity_mps=(12, 0, 0),
            prescribed_start_height_m=20, pitch_attitude_deg=0, rotor_flow_provider=rotor_inputs,
            hy_mode='equation',
        )
        result = tmpe.simulate_transition(self.takeoff, self.aircraft, self.environment,
                                          self.polar, .2, .1, (60, 50), **start)
        self.assertEqual(seen, [(80, 70), (70, 60), (60, 50)])
        self.assertEqual(result['elapsed_s'], .2)
        delta3 = math.tan(math.radians(-15))
        for step, row in enumerate(result['rows']):
            left_induced = .08 + .01 * step
            if step == 2:
                left_induced, iterations, status, _ = tmpe.calculate_xv15_induced_inflow(
                    thrust_n=123, dn_n=row['left_in_plane_dn_n'], mu=row['mu_left'],
                    lambda_zero=row['left_in_plane_lambda_zero'], tip_loss_factor=.9,
                    ground_effect_factor=.8, washout=.25, side_by_side_factor=.05, tandem_factor=0,
                    report_equation=True,
                )
                self.assertEqual(status, 'CONVERGED')
                self.assertEqual(row['left_in_plane_induced_inflow_status'], status)
                self.assertEqual(row['left_in_plane_induced_iteration_count'], iterations)
            for side, induced, lateral_flap, coefficient in (
                ('left', left_induced, .3 + .05 * step, .2),
                ('right', .1 + .01 * step, None if step == 1 else .4, .3 if step < 2 else None),
            ):
                self.assertEqual(row[f'{side}_in_plane_induced_inflow'], induced)
                if lateral_flap is None:
                    self.assertIsNone(row[f'{side}_rotor_h_n'])
                    self.assertIsNone(row[f'{side}_rotor_y_n'])
                    self.assertIn('b-bar1', row[f'{side}_rotor_h_bar_n_reason'])
                    self.assertIn('b-bar1', row[f'{side}_rotor_y_bar_n_reason'])
                    for axis in ('h', 'y'):
                        self.assertIn('wind-mast lateral flapping b-bar1 (rad, NASA CR-166536',
                                      row[f'{side}_nasa_rotor_{axis}_first_blockers'])
                else:
                    scale = row[f'{side}_in_plane_q6_n']
                    inflow = induced + row[f'{side}_in_plane_lambda_zero']
                    coupling = delta3 * 8 * .4 * inflow**2 / 9
                    expected_y = scale * (.4 * (lateral_flap - 2 * (2 * induced) / 3) - coupling * .1)
                    self.assertAlmostEqual(row[f'{side}_rotor_y_n'], expected_y)
                    if coefficient is None:
                        self.assertIsNone(row[f'{side}_rotor_h_n'])
                        self.assertIn('C₁R/L', row[f'{side}_rotor_h_bar_n_reason'])
                        self.assertEqual(row[f'{side}_nasa_rotor_h_first_blockers'], tmpe.H_BAR_BLOCKER)
                        self.assertEqual(row[f'{side}_nasa_rotor_y_first_blockers'], '')
                    else:
                        drag = .05 * math.hypot(1, 4 * inflow / 3)
                        expected_h = scale * (.4 * .1 - coefficient * inflow * 1.5 * .1
                                              + coupling * lateral_flap + drag * 4 * row[f'mu_{side}'] / 3)
                        self.assertAlmostEqual(row[f'{side}_rotor_h_n'], expected_h)
            self.assertIsNone(row['net_forward_n'])
            self.assertIsNone(row['net_up_n'])

        seen.clear()
        practice = tmpe.simulate_transition(self.takeoff, self.aircraft, self.environment,
                                            self.polar, .2, .1, (60, 50),
                                            allow_illustrative_hy=True, **start)['rows'][-1]
        self.assertIsNotNone(practice['right_rotor_h_n'])
        self.assertIn('ILLUSTRATIVE', practice['right_rotor_h_status'])
        self.assertIn('UNVALIDATED', practice['right_rotor_h_status'])
        self.assertEqual(practice['left_rotor_h_n'], result['rows'][-1]['left_rotor_h_n'])

    def test_cli_hy_modes_keep_missing_loads_out_of_strict_force_balance(self):
        label = 'NASA-reported reference'
        for mode in ('equation', 'a31-reference'):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as directory:
                output = io.StringIO()
                audit = Path(directory) / 'audit.csv'
                args = ['--rotor-model', 'unsupported', '--duration', '1', '--transition-duration', '.2',
                        '--transition-strict', '--transition-start-height-m', '1524',
                        '--transition-start-velocity', f'{80 * 1852 / 3600}:0:0',
                        '--transition-pitch-deg', '0', '--transition-end', '75:75',
                        '--transition-flaps', '40:25', '--phase2-hy-mode', mode, '--transition-audit', str(audit)]
                with patch('builtins.input', side_effect=['', '0', '', '', '']), contextlib.redirect_stdout(output):
                    tmpe.main(args)
                with audit.open(newline='') as stream:
                    row, = csv.DictReader(stream)
                report_files = {file.name for file in Path(directory).rglob('*.csv')}
                self.assertEqual(report_files, {'audit.csv', 'stage2_checkpoints.csv', 'stage2_blockers.csv',
                                                'stage2_rotors.csv', 'stage2_aero.csv'})
                self.assertEqual(row['phase2_hy_mode'], mode)
                self.assertEqual(row['phase2_motion_mode'], 'NOT ADVANCED')
                self.assertEqual(row['net_forward_n'], '')
                self.assertEqual(row['net_up_n'], '')
                for side in ('left', 'right'):
                    self.assertEqual(float(row[f'{side}_nacelle_deg']), 75)
                    self.assertEqual(row[f'{side}_rotor_h_n'], '')
                    self.assertEqual(row[f'{side}_rotor_y_n'], '')
                if mode == 'equation':
                    self.assertNotIn(label, output.getvalue())
                    self.assertIn('H/Y equation mode — NASA CR-166536 method selected', output.getvalue())
                    self.assertIn('NASA H/Y forces — UNAVAILABLE (0 of 4 calculated)', output.getvalue())
                    self.assertIn('• First H/Y blocker — ', output.getvalue())
                    self.assertIn('induced inflow ratio λᵢ (dimensionless', output.getvalue())
                    self.assertIn('H/Y input file — none supplied', output.getvalue())
                    self.assertIn('blade-pitch constant CS0 (dimensionless, NASA CR-166536 p. A-21)',
                                  row['left_nasa_in_plane_missing_inputs'])
                    self.assertNotIn('External hub airflow blockers', output.getvalue())
                    self.assertFalse(row.get('a31_reference_h_n'))
                    self.assertIn('C₁R/L', row['left_nasa_in_plane_missing_inputs'])
                else:
                    self.assertIn(label, output.getvalue())
                    self.assertIn('H/Y mode — NASA A-31 reference display selected', output.getvalue())
                    self.assertIn('NASA H/Y forces — NOT EVALUATED', output.getvalue())
                    self.assertEqual(row['a31_reference_label'], label)
                    self.assertIn('condition mismatch', row['a31_reference_match_status'].lower())
                    self.assertIn('rpm', row['a31_reference_match_reason'].lower())
                    for condition in ('80.01 kt calibrated', '80 kt true', '75° nacelle / 15° mast', '13,000 lb', '5,000 ft',
                                      '589 rpm', '40° flap', '25° flaperon'):
                        self.assertIn(condition, row['a31_reference_condition'])
                    for axis, lbf, newtons in (('h', 147.18, 654.689), ('y', 29.77, 132.424)):
                        self.assertEqual(float(row[f'a31_reference_{axis}_lbf']), lbf)
                        self.assertAlmostEqual(float(row[f'a31_reference_{axis}_n']), newtons, places=3)
                        self.assertIn(f'{newtons:.3f} N', output.getvalue())

    def test_cli_hy_reference_applies_only_at_matching_condition(self):
        # Arbitrary software-test values exercise provenance and condition matching.
        operating = dict(lift_slope_per_rad=5, cs0=0, cs1=0, cs2=.4, cc1=0, cc2=0, profile_drag_factor=.05,
                         h_inflow_c1_per_rotor=.2, induced_inflow=.1, inflow_distribution=1.5,
                         coning_rad=.02, longitudinal_flap_rad=.01, lateral_flap_rad=.02,
                         lateral_cyclic_mast_rad=.02, longitudinal_cyclic_mast_rad=.01)
        point = dict(rpm=589, thrust_n=20_000, operating=operating)
        config = dict(source='Synthetic H/Y test fixture',
                      condition=dict(body_velocity_mps=[20, 0, -1], body_rates_rad_s=[0, 0, 0],
                                     mast_angles_deg=[45, 45], air_density_kg_m3=1.225, temperature_c=15,
                                     height_agl_m=20), rotors=dict(left=point, right=point))
        with tempfile.TemporaryDirectory() as folder:
            audit_path = Path(folder) / 'audit.csv'
            reference_path = Path(folder) / 'reference.json'
            reference_path.write_text(json.dumps(config), encoding='utf-8')
            flags = ['--rotor-model', 'unsupported', '--duration', '1', '--transition-duration', '.1',
                     '--transition-kinematic', '25:0:1', '--transition-start-height-m', '20',
                     '--transition-end', '45:45', '--transition-pitch-deg', '0',
                     '--transition-audit', str(audit_path), '--phase2-hy-inputs', str(reference_path)]
            with patch('builtins.input', side_effect=[''] * 5), contextlib.redirect_stdout(io.StringIO()) as output:
                tmpe.main(flags)
            with audit_path.open(newline='') as stream:
                matching, changed = csv.DictReader(stream)
            del operating['induced_inflow']
            del point['rpm']
            del point['thrust_n']
            del config['condition']['body_velocity_mps']
            point['blade_configuration'] = {'twist_active_segments': 8}
            reference_path.write_text(json.dumps(config), encoding='utf-8')
            selected = tmpe.XV15_HY_INPUTS['load_hy_reference'](reference_path)
            self.assertEqual(selected['rotors']['left']['operating']['h_inflow_c1_per_rotor'], .2)
            self.assertNotIn('rpm', selected['rotors']['left'])
            self.assertNotIn('thrust_n', selected['rotors']['left'])
            self.assertEqual(selected['rotors']['left']['blade_configuration']['twist_active_segments'], 8)
        self.assertEqual(matching['phase2_hy_reference_status'], 'MATCHED / ASSUMED INPUTS APPLIED')
        self.assertEqual(matching['left_rotor_rpm'], '589')
        self.assertEqual(matching['left_in_plane_h_lambda_coefficient'], '0.2')
        self.assertIn('ASSUMED', matching['left_in_plane_h_lambda_coefficient_status'])
        self.assertIn('Synthetic H/Y test fixture', matching['left_in_plane_h_lambda_coefficient_source'])
        for side in ('left', 'right'):
            for axis in ('h', 'y'):
                self.assertTrue(matching[f'{side}_rotor_{axis}_n'])
                self.assertIn('ASSUMED', matching[f'{side}_rotor_{axis}_status'])
        self.assertIn('ASSUMED', matching['wing_alpha_status'])
        self.assertEqual(changed['phase2_hy_reference_status'], 'MISMATCH')
        self.assertIn('height_agl_m', changed['phase2_hy_reference_reason'])
        self.assertEqual(float(changed['left_rotor_rpm']), 565)
        self.assertEqual(changed['left_rotor_h_n'], '')
        self.assertEqual(changed['left_in_plane_h_lambda_coefficient'], '')
        self.assertIn('Left C₁R/L — 0.2 | ASSUMED / REFERENCE CONDITION', output.getvalue())
        self.assertIn('MISMATCH at Phase 2 t = 0.1 s', output.getvalue())

    def test_latest_handoff_only_calculates_illustrative_hy_after_opt_in(self):
        flags = ['--rotor-model', 'prototype-fixed-ct', '--prototype-ct', '0.02',
                 '--duration', '10', '--transition-duration', '0.2', '--transition-force-demo']
        options = {
            'equation': ['--transition-pitch-mode', 'nasa-trim'],
            'illustrative': ['--transition-fixed-test-pitch-deg', '0'],
        }
        for mode, pitch in options.items():
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as directory:
                path = Path(directory) / 'audit.csv'
                with patch('builtins.input', side_effect=[''] * 5), contextlib.redirect_stdout(io.StringIO()) as output:
                    tmpe.main([*flags, *pitch, '--phase2-hy-mode', mode, '--transition-audit', str(path)])
                with path.open(newline='') as file:
                    row, = csv.DictReader(file)
                self.assertAlmostEqual(float(row['height_agl_m']), 472.5, delta=.1)
                self.assertAlmostEqual(float(row['vertical_velocity_mps']), 94.5, delta=.1)
                self.assertEqual((row['cl'], row['cd']), ('', ''))
                if mode == 'equation':
                    self.assertIn('inapplicable', row['pitch_attitude_reason'].lower())
                    self.assertEqual(row['audit_record'], 'PREFLIGHT ONLY')
                    self.assertEqual(row['pitch_trim_airspeed_kt'], '')
                    self.assertIn('speed magnitude, rejected for trim lookup', output.getvalue())
                    self.assertIn('Blocked calculations — full body and hub airflow', output.getvalue())
                    self.assertNotIn('H/Y input file', output.getvalue())
                    self.assertEqual(row['wing_alpha_deg'], '')
                    self.assertEqual(row['left_rotor_h_n'], '')
                else:
                    self.assertNotIn('External hub airflow blockers', output.getvalue())
                    self.assertNotIn('NASA-reported reference', output.getvalue())
                    self.assertIn('outside supported bands', row['cl_lookup_reason'])
                    self.assertIn('outside supported bands', row['cd_lookup_reason'])
                    for side in ('left', 'right'):
                        for value, status in (
                            (f'{side}_hub_u_mast_mps', f'{side}_hub_velocity_status'),
                            (f'mu_{side}', f'{side}_advance_ratio_status'),
                            (f'{side}_in_plane_lambda_zero', f'{side}_in_plane_lambda_zero_status'),
                            (f'{side}_wind_azimuth_rad', f'{side}_wind_azimuth_status'),
                        ):
                            self.assertNotEqual(row[value], '')
                            self.assertEqual(row[status], 'CALCULATED')
                        self.assertTrue(row[f'{side}_rotor_h_n'])
                        self.assertTrue(row[f'{side}_rotor_y_n'])
                        self.assertEqual(row[f'{side}_in_plane_h_lambda_coefficient_source'],
                                         'TMPE software-test assumption')
                        self.assertEqual(row[f'{side}_in_plane_h_lambda_coefficient_status'],
                                         'ILLUSTRATIVE / UNVALIDATED')

    def test_a31_condition_match_checks_both_rotors_and_available_settings(self):
        reference = tmpe.XV15_TRIM_BENCHMARK['a31_hy_reference']
        at_reference = dict(spatial_airspeed_mps=80 * 1852 / 3600, mass_kg=13000 * .45359237,
                            height_agl_m=24, flap_deg=40, flaperon_deg=25, left_nacelle_deg=75,
                            right_nacelle_deg=75, left_beta_m_deg=15, right_beta_m_deg=15,
                            left_rotor_rpm=589, right_rotor_rpm=589, fuselage_alpha_deg=.655)

        def compare(row):
            return reference(row, ground_elevation_m=1500)

        self.assertEqual(compare(at_reference)['a31_reference_match_status'], 'condition match')
        for overrides, reason in (
            (dict(right_rotor_rpm=565), 'Right rotor speed'),
            (dict(flaperon_deg=None), 'Flaperon unavailable'),
            (dict(height_agl_m=1524), 'MSL altitude'),
            (dict(fuselage_alpha_deg=None), 'Angle of attack unavailable'),
            (dict(fuselage_alpha_deg=0), 'Angle of attack 0 °'),
        ):
            with self.subTest(overrides=overrides):
                result = compare(at_reference | overrides)
                self.assertEqual(result['a31_reference_match_status'], 'condition mismatch')
                self.assertIn(reason, result['a31_reference_match_reason'])

    def test_aerodynamic_segment_count_reuses_report_twist_stations(self):
        blade = tmpe.xv15_gtrs_blade_inputs(self.aircraft)
        pitched = tmpe.replace(blade, twist_active_segments=8, root_collective_rad=.65)
        direct = tmpe.replace(pitched, twist_stations=blade.geometric_twist_stations[:9])
        options = dict(mu=.25, tip_mach=.7, mast_angle_deg=15, density=1.225, radius=3.81,
                       tip_speed=235, solidity=.089, blade_count=3, thrust_n=20_000,
                       omega_effective=61.68, precone_rad=None, precone_source='')
        resolved, audit = tmpe.calculate_xv15_blade_performance(pitched, **options)
        explicit, _ = tmpe.calculate_xv15_blade_performance(direct, **options)
        for key in ('cs0', 'cs1', 'cs2', 'cc1', 'cc2'):
            self.assertAlmostEqual(resolved[key], explicit[key])
        self.assertIn('NASA CR-166536 p. B-16', audit['in_plane_tw1_0_source'])

    def test_user_pitch_mode_preserves_legacy_pitch_input_and_airflow(self):
        start = dict(prescribed_velocity_mps=(12, 3, 2), prescribed_start_height_m=20)
        legacy = self.transition(pitch_attitude_deg=-6, **start)
        explicit = self.transition(pitch_mode='user', pitch_attitude_deg=-6, **start)
        for legacy_row, explicit_row in zip(legacy['rows'], explicit['rows']):
            self.assertEqual(legacy_row['pitch_mode'], 'USER')
            self.assertEqual(explicit_row['pitch_mode'], 'USER')
            self.assertEqual(explicit_row['pitch_attitude_status'], 'USER-PRESCRIBED')
            self.assertEqual(explicit_row['pitch_attitude_deg'], -6)
            for key in ('pitch_attitude_deg', 'body_u_mps', 'body_v_mps', 'body_w_mps', 'fuselage_alpha_rad'):
                self.assertEqual(explicit_row[key], legacy_row[key])

    def test_fixed_test_pitch_is_illustrative_and_independent_of_trajectory(self):
        start = dict(prescribed_velocity_mps=(12, 3, 2), prescribed_start_height_m=20)
        fixed = self.transition(pitch_mode='fixed-test', fixed_test_pitch_deg=6, **start)
        off = self.transition(pitch_mode='off', **start)
        self.assertEqual(fixed['elapsed_s'], .2)
        self.assertEqual(fixed['final_state'].height_agl_m, off['final_state'].height_agl_m)
        self.assertEqual(fixed['final_state'].forward_distance_m, off['final_state'].forward_distance_m)
        for fixed_row, off_row in zip(fixed['rows'], off['rows']):
            self.assertEqual(fixed_row['pitch_mode'], 'FIXED TEST VALUE')
            self.assertEqual(fixed_row['pitch_attitude_deg'], 6)
            self.assertEqual(fixed_row['pitch_attitude_status'], 'FIXED TEST VALUE / SOFTWARE ASSUMPTION')
            self.assertEqual(fixed_row['body_velocity_status'], 'CALCULATED')
            self.assertEqual(off_row['pitch_mode'], 'OFF')
            self.assertEqual(off_row['pitch_attitude_status'], 'UNAVAILABLE')
            self.assertTrue(off_row['pitch_attitude_reason'])
            for key in ('pitch_attitude_deg', 'body_u_mps', 'body_w_mps', 'fuselage_alpha_rad', 'wing_alpha_rad'):
                self.assertIsNone(off_row[key], msg=key)

    def test_explicit_pitch_off_disables_aoa_dependent_user_polar_only(self):
        start = dict(initial_velocity_mps=(12, 0, 0), prescribed_start_height_m=20,
                     force_demonstration=True, pitch_mode='off')
        user_polar = tmpe.TransitionPolar(((-180, .5, .1), (180, .5, .1)), 'Test table', 'USER-SUPPLIED / UNVALIDATED')
        with_polar = tmpe.simulate_transition(self.takeoff, self.aircraft, self.environment, user_polar,
                                             .2, .1, (90, 90), **start)
        self.assertEqual(with_polar['elapsed_s'], 0)
        blocked_row, = with_polar['rows']
        self.assertIsNone(blocked_row['wing_alpha_rad'])
        self.assertIsNone(blocked_row['wing_alpha_deg'])
        self.assertIsNone(blocked_row['lift_n'])
        self.assertIsNone(blocked_row['drag_n'])

        constant_coefficients = tmpe.simulate_transition(self.takeoff, self.aircraft, self.environment, None,
                                                         .2, .1, (90, 90), **start)
        self.assertEqual(constant_coefficients['elapsed_s'], .2)
        self.assertGreater(constant_coefficients['rows'][0]['lift_n'], 0)
        self.assertGreater(constant_coefficients['rows'][0]['drag_n'], 0)

    def test_fixed_test_pitch_cannot_substitute_for_missing_rotor_forces(self):
        result = self.transition(initial_velocity_mps=(12, 0, 0), prescribed_start_height_m=20,
                                 force_demonstration=True, illustrative_rotor_flow=True,
                                 pitch_mode='fixed-test', fixed_test_pitch_deg=6)
        self.assertEqual(result['elapsed_s'], 0)
        row, = result['rows']
        self.assertEqual(row['pitch_attitude_deg'], 6)
        self.assertEqual(row['body_velocity_status'], 'CALCULATED')
        self.assertIn('CG body air-relative U, V, W', row['pitch_enabled_quantities'])
        self.assertIn('Left λᵢ', row['blocker_induced_inflow'])
        self.assertIn('Left H/Y', row['blocker_in_plane_forces'])
        for key in ('left_rotor_h_n', 'left_rotor_y_n', 'right_rotor_h_n', 'right_rotor_y_n', 'net_up_n'):
            self.assertIsNone(row[key], msg=key)

    def test_nasa_trim_is_one_steady_point_and_only_reused_while_it_holds(self):
        for end, expected in (((90, 90), [3, 3, 3]), ((60, 60), [3, None, None])):
            lookup = unittest.mock.Mock(return_value=(3, ''))
            with self.subTest(end=end), patch.dict(tmpe.XV15_TRIM_PITCH, estimate_trim_pitch=lookup):
                result = tmpe.simulate_transition(
                    self.takeoff, self.aircraft, self.environment, self.polar, .2, .1, end,
                    prescribed_start_angles_deg=(90, 90), prescribed_velocity_mps=(40, 0, 0),
                    prescribed_start_height_m=20, pitch_mode='nasa-trim',
                )
                lookup.assert_called_once_with(45 / tmpe.XV15_TRIM_PITCH['MPS_PER_KNOT'], 90)
                self.assertEqual([row['pitch_attitude_deg'] for row in result['rows']], expected)
                initial = result['rows'][0]
                self.assertEqual(initial['pitch_attitude_status'], tmpe.NASA_TRIM_PITCH_STATUS)
                self.assertAlmostEqual(initial['body_u_mps'], 45 * math.cos(math.radians(3)))
                self.assertAlmostEqual(initial['body_w_mps'], 45 * math.sin(math.radians(3)))

    def test_nasa_trim_chart_interpolates_only_between_supported_curves(self):
        lookup = tmpe.XV15_TRIM_PITCH['estimate_trim_pitch']
        for speed, nacelle, approximate_pitch in ((80, 75, 3.3), (80, 90, -8.7), (100, 0, 11.6)):
            with self.subTest(speed=speed, nacelle=nacelle):
                pitch, reason = lookup(speed, nacelle)
                self.assertEqual(reason, '')
                self.assertAlmostEqual(pitch, approximate_pitch, delta=.8)
        midpoint, reason = lookup(100, 67.5)
        self.assertEqual(reason, '')
        self.assertAlmostEqual(midpoint, (lookup(100, 60)[0] + lookup(100, 75)[0]) / 2)
        for speed, nacelle in ((80, 0), (200, 75), (150, 67.5)):
            with self.subTest(speed=speed, nacelle=nacelle):
                pitch, reason = lookup(speed, nacelle)
                self.assertIsNone(pitch)
                self.assertTrue(reason)

    def test_nasa_trim_pitch_leaves_out_of_domain_conditions_unavailable(self):
        for angles, velocity, reason in (
            ((75, 60), (50, 0, 0), 'common left/right nacelle angle'),
            ((75, 75), (300, 0, 0), 'airspeed'),
            ((75, 75), (-50, 0, 0), 'backward'),
            ((0, 0), (0, 0, 94.5), 'inapplicable to vertically dominated air-relative motion'),
            ((75, 75), (40, 0, .1), 'requires level air-relative motion'),
            ((75, 75), (40, 2, 0), 'aligned with aircraft heading'),
        ):
            with self.subTest(angles=angles, velocity=velocity):
                result = tmpe.simulate_transition(
                    self.takeoff, self.aircraft, self.environment, self.polar, .2, .1, angles,
                    prescribed_start_angles_deg=angles, prescribed_velocity_mps=velocity,
                    prescribed_start_height_m=20, pitch_mode='nasa-trim',
                )
                self.assertEqual(result['elapsed_s'], .2)
                self.assertEqual(result['status'], 'PRESCRIBED')
                for row in result['rows']:
                    self.assertEqual(row['pitch_mode'], 'NASA TRIM ESTIMATE')
                    self.assertEqual(row['pitch_attitude_status'], 'UNAVAILABLE / INAPPLICABLE')
                    self.assertIsNone(row['pitch_trim_airspeed_kt'])
                    self.assertIsNone(row['pitch_trim_nacelle_deg'])
                    self.assertIn(reason, row['pitch_attitude_reason'].lower())
                    self.assertEqual(row['wing_pylon_lookup_status'], 'UNAVAILABLE / WING AOA REQUIRED')
                    for key in ('pitch_attitude_deg', 'body_u_mps', 'body_w_mps', 'fuselage_alpha_rad',
                                'wing_alpha_deg', 'cl', 'cd', 'mu_left', 'left_in_plane_induced_inflow',
                                'left_rotor_h_n', 'left_rotor_y_n'):
                        self.assertIsNone(row[key], msg=key)

    def test_strict_rejects_fixture_handoff_and_reports_only_the_start_blocker(self):
        takeoff = tmpe.simulate_takeoff(self.aircraft, self.environment, 5, .1,
                                        rotor_model='prototype-fixed-ct', ct_override=.02)
        result = tmpe.simulate_transition(takeoff, self.aircraft, self.environment, self.polar,
                                          1., .1, (0, 0), force_demonstration=False)
        self.assertEqual(result['rows'], [])
        self.assertEqual(result['elapsed_s'], 0)
        self.assertIn('--transition-start-height-m', result['first_blocker'])
        self.assertIn('--transition-start-velocity', result['first_blocker'])
        preflight = result['preflight_audit']
        self.assertEqual(preflight['phase2_start_acceptance_status'], 'REJECTED')
        self.assertAlmostEqual(preflight['phase1_handoff_height_agl_m'], 118.1, delta=.1)
        self.assertIn('SOFTWARE FIXTURE', preflight['phase1_handoff_model_status'])
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
            audit_path = Path(folder) / 'strict.csv'
            tmpe.report_timed_transition(result, audit_path)
            with (Path(folder) / 'strict_reports' / 'stage2_blockers.csv').open(newline='') as stream:
                blockers = {row['subsystem']: row for row in csv.DictReader(stream)}
        self.assertEqual(set(blockers), {'Initial state'})
        self.assertEqual(blockers['Initial state']['missing_inputs'], result['first_blocker'])
        self.assertIn('induced inflow, H/Y', preflight['phase2_blocked_calculations'])

    def test_strict_audits_explicit_state_without_using_held_thrust_as_operating_t(self):
        result = self.transition(pitch_attitude_deg=6, initial_velocity_mps=(25, 3, 0),
                                 prescribed_start_height_m=20, force_demonstration=False)
        first, = result['rows']
        self.assertEqual(result['force_advanced_axes'], ())
        self.assertEqual(result['first_blocker'], 'left mast-axis T')
        self.assertGreater(first['left_thrust_n'], 0)
        for side in ('left', 'right'):
            self.assertIsNone(first[f'{side}_rotor_t_n'])
            self.assertIsNone(first[f'{side}_in_plane_induced_inflow'])
            self.assertIsNotNone(first[f'mu_{side}'])
            self.assertIsNotNone(first[f'{side}_in_plane_lambda_zero'])
            self.assertIsNotNone(first[f'{side}_wind_azimuth_rad'])
        for key in ('total_body_fx_n', 'total_body_fy_n', 'total_body_fz_n', 'total_body_roll_moment_nm',
                    'total_body_pitch_moment_nm', 'total_body_yaw_moment_nm'):
            self.assertIsNone(first[key])
            self.assertEqual(first[key + '_status'], 'UNAVAILABLE')

    def test_staged_conversion_finishes_before_strict_force_evaluation(self):
        with patch.object(tmpe, 'transition_rotor_inputs', wraps=tmpe.transition_rotor_inputs) as rotor_inputs:
            result = tmpe.simulate_transition(
                self.takeoff, self.aircraft, self.environment, self.polar, 10, .6, (0, 20),
                conversion_duration_s=6.25, prescribed_start_angles_deg=(80, 70),
                prescribed_start_height_m=20, initial_velocity_mps=(25, 3, 1),
                pitch_attitude_deg=6, force_demonstration=False,
            )
        conversion = result['conversion']
        self.assertEqual(conversion['status'], 'COMPLETED')
        self.assertEqual(conversion['elapsed_s'], 6.25)
        first, interior, *_, final = conversion['checkpoints']
        self.assertEqual((first['conversion_time_s'], first['left_nacelle_deg'], first['right_nacelle_deg']),
                         (0, 80, 70))
        self.assertAlmostEqual(interior['conversion_time_s'], 2.4)
        self.assertAlmostEqual(interior['left_nacelle_deg'], 80 * (1 - 2.4 / 6.25))
        self.assertAlmostEqual(interior['right_nacelle_deg'], 70 + 2.4 / 6.25 * (20 - 70))
        self.assertEqual((final['conversion_time_s'], final['left_nacelle_deg'], final['right_nacelle_deg']),
                         (6.25, 0, 20))
        rotor_inputs.assert_called_once()
        row, = result['rows']
        self.assertEqual((row['phase2_time_s'], result['elapsed_s']), (0, 0))
        self.assertEqual(row['simulation_time_s'], self.takeoff['elapsed_s'] + 6.25)
        self.assertEqual((row['left_nacelle_deg'], row['right_nacelle_deg']), (0, 20))
        self.assertEqual((row['height_agl_m'], row['forward_distance_m'], row['lateral_distance_m']), (20, 0, 0))
        self.assertEqual((row['forward_velocity_mps'], row['lateral_velocity_mps'], row['vertical_velocity_mps']),
                         (25, 3, 1))
        self.assertEqual(result['first_blocker'], 'left mast-axis T')
        self.assertEqual(result['force_advanced_axes'], ())
        self.assertIsNone(row['net_forward_n'])
        self.assertIsNone(row['net_up_n'])

    def test_staged_flight_waits_for_known_conversion_start_angles(self):
        takeoff = dict(self.takeoff, nacelle_angle_deg=None)
        with patch.object(tmpe, 'transition_rotor_inputs') as rotor_inputs:
            result = tmpe.simulate_transition(
                takeoff, self.aircraft, self.environment, self.polar, 10, .1, (0, 0),
                conversion_duration_s=12, prescribed_start_height_m=20,
                initial_velocity_mps=(25, 0, 0), pitch_attitude_deg=0, force_demonstration=False,
            )
        rotor_inputs.assert_not_called()
        self.assertEqual(result['conversion']['status'], 'BLOCKED')
        self.assertEqual(result['conversion']['elapsed_s'], 0)
        self.assertEqual(result['rows'], [])
        self.assertEqual(result['final_state'].elapsed_s, takeoff['elapsed_s'])
        self.assertIn('--transition-start', result['first_blocker'])

    def test_prescribed_phase2_reaches_requested_end_with_unavailable_forces(self):
        takeoff = tmpe.simulate_takeoff(self.aircraft, self.environment, 1, .1, rotor_model='unsupported')
        strict = tmpe.simulate_transition(takeoff, self.aircraft, self.environment, self.polar, 10, .3, (0, 20))
        self.assertEqual(strict['elapsed_s'], 0)
        self.assertEqual(strict['status'], 'UNAVAILABLE')

        prescribed = tmpe.simulate_transition(takeoff, self.aircraft, self.environment, self.polar, 10, .3, (0, 20),
                                             prescribed_velocity_mps=(25, 1), prescribed_start_height_m=20,
                                             prescribed_start_angles_deg=(75, 65))
        self.assertEqual(prescribed['status'], 'PRESCRIBED')
        self.assertEqual(prescribed['elapsed_s'], 10)
        self.assertEqual(prescribed['final_state'].forward_distance_m, 250)
        self.assertEqual(prescribed['final_state'].height_agl_m, 30)
        first = prescribed['rows'][0]
        self.assertEqual((first['left_nacelle_deg'], first['right_nacelle_deg']), (75, 65))
        self.assertEqual(first['phase1_handoff_left_nacelle_deg'], 90)
        self.assertEqual(first['phase2_start_nacelle_source'], 'USER-PRESCRIBED')
        final = prescribed['rows'][-1]
        self.assertEqual((final['left_nacelle_deg'], final['right_nacelle_deg']), (0, 20))
        self.assertEqual(final['phase2_force_balance_role'], 'DIAGNOSTIC ONLY')
        self.assertEqual(final['force_balance_status'], 'UNAVAILABLE')
        self.assertIsNone(final['net_up_n'])
        self.assertIsNone(final['left_rotor_h_n'])
        self.assertIsNone(final['pitch_attitude_deg'])
        with tempfile.TemporaryDirectory() as folder, contextlib.redirect_stdout(io.StringIO()):
            audit_path = Path(folder) / 'audit.csv'
            tmpe.report_timed_transition(prescribed, audit_path)
            with (Path(folder) / 'audit_reports' / 'stage2_checkpoints.csv').open(newline='') as stream:
                checkpoints = list(csv.DictReader(stream))
        self.assertEqual(float(checkpoints[-1]['phase2_time_s']), 10)
        self.assertEqual(checkpoints[-1]['phase2_status'], 'PRESCRIBED')
        self.assertEqual(checkpoints[-1]['net_up_n'], '')

    def test_spatial_kinematics_preserve_initial_rate_provenance_and_exact_duration(self):
        result = tmpe.simulate_transition(
            self.takeoff, self.aircraft, self.environment, self.polar, .25, .1, (35, 45),
            prescribed_velocity_mps=(12, 3, 2), prescribed_start_height_m=20,
            prescribed_start_angles_deg=(60, 65), roll_attitude_deg=5, pitch_attitude_deg=4,
            heading_deg=90, initial_body_rates_rad_s=(.01, .02, .03),
        )
        first, *_, final = result['rows']
        self.assertEqual(result['elapsed_s'], .25)
        self.assertEqual(result['force_advanced_axes'], ())
        self.assertAlmostEqual(final['height_agl_m'], 20.5)
        self.assertAlmostEqual(final['east_distance_m'], 3)
        self.assertAlmostEqual(final['north_distance_m'], -.75)
        self.assertEqual(first['body_rates_status'], 'USER-PRESCRIBED')
        self.assertEqual(first['body_q_rad_s'], .02)
        self.assertIsNotNone(first['body_rate_coupling_x_mps2'])
        self.assertIsNone(final['body_q_rad_s'])
        self.assertIsNone(final['mu_left'])
        self.assertIsNone(final['mu_right'])
        for row in result['rows']:
            for side in ('left', 'right'):
                self.assertIsNotNone(row[f'{side}_cg_external_mu_shaft'])
                self.assertIsNotNone(row[f'{side}_cg_external_lambda_zero_shaft'])
                self.assertIsNotNone(row[f'{side}_cg_external_xi_rad'])
        self.assertIsNone(final['total_body_fy_n'])
        self.assertEqual(final['roll_attitude_deg'], 5)
        self.assertEqual(final['roll_attitude_status'], 'USER-PRESCRIBED')

    def test_fixed_body_rate_mode_uses_cg_airflow_without_hub_offsets(self):
        result = self.transition(
            prescribed_velocity_mps=(12, 3, 2), prescribed_start_height_m=20,
            pitch_attitude_deg=4, body_rate_mode='fixed',
        )
        self.assertEqual(result['status'], 'PRESCRIBED')
        for row in result['rows']:
            self.assertEqual(row['body_rates_status'], 'ASSUMED')
            self.assertEqual(tuple(row[f'body_{axis}_rad_s'] for axis in 'pqr'), (0, 0, 0))
            self.assertEqual(row['hub_geometry_status'], 'UNAVAILABLE')
            self.assertFalse(row.get('body_rate_geometry_blocker'))
            for side in ('left', 'right'):
                self.assertEqual(row[f'{side}_hub_velocity_status'], 'CALCULATED')
                self.assertEqual(row[f'{side}_rotor_omega_effective_rad_s'], row[f'{side}_rotor_omega_rad_s'])
                for axis in 'uvw':
                    self.assertEqual(row[f'{side}_hub_{axis}_body_mps'], row[f'body_{axis}_mps'])

    def test_prescribed_body_rates_apply_through_the_asymmetric_nacelle_schedule(self):
        rates = (.1, .2, .3)
        point = tmpe.XV15RotorOperatingPoint(565, 30000, 3000, -4000)
        provider_inputs = tmpe.XV15RotorInputs(
            'Synthetic asymmetric rotor fixture', body_velocity_mps=(5, 1, 2),
            body_rates_rad_s=(0, 0, 0), lateral_mast_tilt_deg=12,
            left=point, right=point, left_hub_offset_body_m=(2, -3, -1),
            right_hub_offset_body_m=(3, 4, -2),
            left_hub_offset_source='Left fixture arm', right_hub_offset_source='Right fixture arm',
        )
        result = tmpe.simulate_transition(
            self.takeoff, self.aircraft, self.environment, self.polar, .2, .1, (60, 30),
            prescribed_velocity_mps=(12, 3, 2), prescribed_start_height_m=20,
            prescribed_start_angles_deg=(90, 0), roll_attitude_deg=5, pitch_attitude_deg=4,
            body_rate_mode='prescribed', body_rates_rad_s=rates,
            rotor_flow_provider=lambda state, environment: provider_inputs,
        )
        rows = result['rows']
        self.assertEqual([row['phase2_time_s'] for row in rows], [0, .1, .2])
        self.assertEqual([(row['left_nacelle_deg'], row['right_nacelle_deg']) for row in rows],
                         [(90, 0), (75, 15), (60, 30)])
        self.assertAlmostEqual(result['final_state'].forward_distance_m, 2.4)
        self.assertAlmostEqual(result['final_state'].lateral_distance_m, .6)
        self.assertAlmostEqual(result['final_state'].height_agl_m, 20.4)
        for row in rows:
            self.assertEqual(row['body_rates_status'], 'USER-PRESCRIBED')
            self.assertEqual(tuple(row[f'body_{axis}_rad_s'] for axis in 'pqr'), rates)
            self.assertEqual((row['roll_attitude_deg'], row['pitch_attitude_deg']), (5, 4))
            for side, expected in (('left', (5.7, 1.7, 1.3)), ('right', (3.4, 2.1, 1.8))):
                for axis, value in zip('uvw', expected):
                    self.assertAlmostEqual(row[f'{side}_hub_{axis}_body_mps'], value)
                self.assertIn('fixture arm', row[f'{side}_cg_to_hub_source'])

        # CR-166536 A-16–A-20 with 12° cant. Local mast U/V/W, effective Ω and wind-mast p̂/q̂.
        expected = (
            ((5.7, -1.392565723184, 1.625041755344, 59.501688260991, -.002164115393, .001776685960),
             (1.324051130604, 2.428351005013, -3.4, 59.264476402681, .005856606750, -.001647170648)),
            ((5.748865679243, -1.392565723184, -1.442672557662, 59.407895825035, -.004685320981, .001172999221),
             (2.846661915012, 2.428351005013, -2.282460807565, 59.125440738668, .006281991857, .000376805608)),
        )
        for row, expected_by_side in zip((rows[0], rows[-1]), expected):
            for side, values in zip(('left', 'right'), expected_by_side):
                fields = ('hub_u_mast_mps', 'hub_v_mast_mps', 'hub_w_mast_mps',
                          'rotor_omega_effective_rad_s', 'wind_mast_p_hat', 'wind_mast_q_hat')
                for field, value in zip(fields, values):
                    self.assertAlmostEqual(row[f'{side}_{field}'], value, delta=1e-9)

    def test_strict_prescribed_body_rates_require_complete_offsets_for_both_rotors(self):
        incomplete_geometry = tmpe.XV15RotorInputs(
            'Synthetic geometry fixture', body_velocity_mps=(5, 1, 2), lateral_mast_tilt_deg=1,
            left_hub_offset_body_m=(2, -3, -1), right_hub_offset_body_m=(3, 4, None),
            left_hub_offset_source='Left fixture arm', right_hub_offset_source='Right fixture arm',
        )
        for rates, provider in (
            ((.1, .2, .3), None),
            ((0, 0, 0), lambda state, environment: incomplete_geometry),
        ):
            with self.subTest(rates=rates):
                result = self.transition(
                    force_demonstration=False, initial_velocity_mps=(12, 3, 2), prescribed_start_height_m=20,
                    pitch_attitude_deg=4, body_rate_mode='prescribed', body_rates_rad_s=rates,
                    rotor_flow_provider=provider,
                )
                row, = result['rows']
                self.assertEqual(row['body_rates_status'], 'USER-PRESCRIBED')
                self.assertIn('CG-to-hub', row['body_rate_geometry_blocker'])
                self.assertIn('CG-to-hub', row['blocker_cg'])
                for side in ('left', 'right'):
                    for frame in ('body', 'mast'):
                        self.assertTrue(all(row[f'{side}_hub_{axis}_{frame}_mps'] is None for axis in 'uvw'))
                    self.assertIsNone(row[f'mu_{side}'])

    def test_explicit_force_request_initial_state_is_evaluated_before_handoff_gate(self):
        takeoff = tmpe.simulate_takeoff(self.aircraft, self.environment, 1, .1, rotor_model='unsupported')
        result = tmpe.simulate_transition(
            takeoff, self.aircraft, self.environment, self.polar, .25, .1, (0, 0),
            initial_velocity_mps=(12, 3, 2), prescribed_start_height_m=20,
            prescribed_start_angles_deg=(45, 45), pitch_attitude_deg=4,
        )
        row, = result['rows']
        self.assertEqual(result['force_advanced_axes'], ())
        self.assertEqual(result['elapsed_s'], 0)
        self.assertEqual(row['phase2_motion_mode'], 'NOT ADVANCED')
        self.assertEqual(row['trajectory_status'], 'PHASE 2 INITIAL STATE RETAINED')
        self.assertEqual((row['left_nacelle_deg'], row['right_nacelle_deg']), (45, 45))
        self.assertEqual(row['lateral_velocity_mps'], 3)
        self.assertEqual(row['height_agl_m'], 20)

    def test_left_wake_and_signed_fuselage_drag_do_not_require_paired_inflow(self):
        row = tmpe.calculate_airframe_loads((10, 0, 0), 1.2, 20, (0, 0), (5, None),
                                            None, None, None, None)
        self.assertAlmostEqual(row['left_wing_wake_induced_mps'], 8)
        self.assertIsNone(row['right_wing_wake_induced_mps'])
        self.assertEqual(row['wing_local_wake_status'], 'PARTIAL LOCAL FLOW')
        self.assertIsNone(row['spinner_drag_n'])
        self.assertIsNone(row['pylon_interference_drag_n'])
        self.assertAlmostEqual(row['fuselage_extra_drag_body_force_x_n'], 60 * .5 * .3048**2)
        self.assertAlmostEqual(row['gear_pod_drag_body_force_x_n'], -60 * 1.15 * .3048**2)

    def test_nasa_negative_aoa_requires_defined_brackets_at_both_mast_angles(self):
        polar = tmpe.XV15WingPylonPolar.load((40, 25))
        alpha, mach = -96.040279, .13963306
        selected, _ = polar.evaluate(alpha, 0, mach)
        self.assertAlmostEqual(selected[0][0], .12 * (-90 - alpha) / 10)
        selected, reason = polar.evaluate(alpha, .9, mach)
        self.assertIsNone(selected)
        self.assertIn('required table mast 90 deg', reason)
        self.assertIn('Blank or conflicting AoA row(s) at -100 deg', reason)

    def test_nasa_coefficient_traces_distinguish_exact_interpolated_and_missing(self):
        trace = {}
        selected, reason = self.polar.evaluate(0, 0, .1, trace=trace)
        self.assertEqual(selected[0], [.3, .215])
        self.assertEqual(reason, '')
        self.assertEqual(trace['wing_pylon_lookup_query'], 'QUERIED')
        self.assertEqual(trace['cl_lookup_kind'], 'exact')
        self.assertEqual(trace['cd_lookup_kind'], 'exact')
        self.assertEqual(trace['cl_lookup_csv'], 'xv15_wing_pylon_cl_lookup.csv')
        self.assertEqual(trace['cd_lookup_csv'], 'xv15_wing_pylon_cd_lookup.csv')
        self.assertEqual(trace['cl_lookup_source'], 'Table 4-I p. B-34')
        self.assertEqual(trace['cd_lookup_source'], 'Table 4-III p. B-40')
        self.assertEqual(trace['cl_lookup_rows'], '0° mast, AoA 0°')
        self.assertEqual(trace['cd_lookup_rows'], '0° mast, AoA 0°')
        self.assertNotEqual(trace['cl_lookup_mach_band'], trace['cd_lookup_mach_band'])

        selected, reason = self.polar.evaluate(1, 45, .1, trace=trace)
        self.assertAlmostEqual(selected[0][0], .41375)
        self.assertAlmostEqual(selected[0][1], .12325)
        self.assertEqual(reason, '')
        for name in ('cl', 'cd'):
            self.assertEqual(trace[f'{name}_lookup_kind'], 'interpolated')
            self.assertEqual(trace[f'{name}_lookup_interpolation'], 'AoA and mast angle')
        self.assertEqual(trace['cl_lookup_rows'], '0° mast, AoA 0° and 4° | 90° mast, AoA 0° and 4°')
        self.assertEqual(trace['cd_lookup_rows'], '0° mast, AoA 0° and 4° | 90° mast, AoA 0° and 4°')

        selected, reason = self.polar.evaluate(0, 0, .3, allow_partial=True, trace=trace)
        self.assertEqual(selected[0], [.3, None])
        self.assertEqual(trace['cl_lookup_kind'], 'exact')
        self.assertEqual(trace['cd_lookup_kind'], 'unavailable')
        self.assertEqual(trace['cd_lookup_rows'], '')
        self.assertIn('no matching band', trace['cd_lookup_mach_band'])
        self.assertEqual(trace['cd_lookup_reason'], reason)

    def test_nasa_aoa_bracket_requires_a_shared_mach_band(self):
        flaps = (0, 0)
        first = ('4-I', 'B-34', 0, flaps, (0, .2), {0: .3})
        second = ('4-I', 'B-35', 0, flaps, (.1, .3), {10: .9})
        drag = ('4-III', 'B-40', 0, flaps, (0, .2), {0: .1, 10: .3})
        polar = tmpe.XV15WingPylonPolar(flaps, (first, second), (drag,))
        trace = {}
        selected, reason = polar.evaluate(5, 0, .15, allow_partial=True, trace=trace)
        self.assertEqual(selected[0], [None, .2])
        self.assertIn('no common Mach band', reason)
        self.assertEqual(trace['cl_lookup_kind'], 'unavailable')
        self.assertEqual(trace['cd_lookup_kind'], 'interpolated')

        shared_band = (*second[:4], first[4], second[5])
        polar = tmpe.replace(polar, lift_tables=(first, shared_band))
        selected, reason = polar.evaluate(5, 0, .15, allow_partial=True, trace=trace)
        self.assertAlmostEqual(selected[0][0], .6)
        self.assertIn('B-34', trace['cl_lookup_source'])
        self.assertIn('B-35', trace['cl_lookup_source'])
        self.assertEqual(reason, '')

    def test_prescribed_phase2_keeps_wing_lift_when_drag_lookup_is_unavailable(self):
        self.environment.windspeed = 0
        polar = tmpe.XV15WingPylonPolar.load((20, 12.5))
        alpha = math.radians(-99)
        result = tmpe.simulate_transition(
            self.takeoff, self.aircraft, self.environment, polar, .1, .1, (45, 45),
            rotor_flow_provider=lambda *_: tmpe.XV15RotorFlow('Synthetic zero-resultant check', 0, 0, .15, .15),
            prescribed_velocity_mps=(50 * math.cos(alpha), 0, -50 * math.sin(alpha)),
            prescribed_start_height_m=20, prescribed_start_angles_deg=(45, 45), pitch_attitude_deg=0,
        )
        first = result['rows'][0]
        self.assertAlmostEqual(first['cl'], .0675)
        self.assertIsNone(first['cd'])
        self.assertEqual(first['cl_lookup_kind'], 'interpolated')
        self.assertEqual(first['cd_lookup_kind'], 'unavailable')
        self.assertIn('CD unavailable', first['aero_reason'])
        with contextlib.redirect_stdout(io.StringIO()) as output:
            tmpe.report_coefficient_lookup(result, polar)
        text = output.getvalue()
        self.assertIn('CL — 0.0675 — NASA table interpolation (AoA and mast angle)', text)
        self.assertIn('CD — unavailable', text)
        self.assertIn('Table 4-II p. B-36', text)
        self.assertIn('Blank or conflicting AoA row(s)', text)
        self.assertGreater(first['wing_freestream_base_lift_n'], 0)
        self.assertIsNotNone(first['wing_freestream_lift_body_force_z_n'])
        self.assertIsNone(first['wing_freestream_drag_body_force_z_n'])
        self.assertIsNone(first['total_body_fz_n'])

    def test_a31_benchmark_distinguishes_reference_normalization_and_missing_forces(self):
        benchmark = tmpe.runpy.run_path(str(tmpe.PROJECT_DIR / 'xv15_trim_benchmark.py'))
        with patch.object(tmpe, 'calculate_xv15_rotor_flow', wraps=tmpe.calculate_xv15_rotor_flow) as calculate:
            result = benchmark['evaluate_xv15_trim_benchmark'](
                self.aircraft, tmpe.XV15RotorInputs, tmpe.XV15RotorOperatingPoint, tmpe.XV15InPlaneState,
                calculate, tmpe.XV15_LATERAL_MAST_TILT_DEG, tmpe.XV15_MAST_TILT_SOURCE,
                blade_inputs=tmpe.xv15_gtrs_blade_inputs(self.aircraft),
            )
        self.assertEqual(calculate.call_count, 1)
        for side in ('left', 'right'):
            point = getattr(calculate.call_args.args[0], side)
            self.assertIsNone(point.t_n)
            self.assertIsNone(point.h_n)
            self.assertIsNone(point.y_n)
            self.assertIsNone(point.in_plane_state.induced_inflow)
            self.assertAlmostEqual(point.in_plane_state.root_collective_rad, math.radians(42.6151))
            self.assertAlmostEqual(point.in_plane_state.longitudinal_cyclic_mast_rad, math.radians(1.5568))
            self.assertEqual(point.in_plane_state.lateral_cyclic_mast_rad, 0)
        left = {row['quantity']: row for row in result['rows'] if row['side'] == 'left'}
        self.assertAlmostEqual(left['shaft tip speed (ft/s)']['calculated'], 771, places=2)
        self.assertEqual(left['advancing tip speed (ft/s)']['printed'], '902.1')
        self.assertAlmostEqual(left['advancing tip speed (ft/s)']['difference'], 0, delta=.05)
        self.assertAlmostEqual(left['advance ratio']['difference'], 0, delta=.0001)
        self.assertAlmostEqual(left['total inflow ratio']['difference'], 0, delta=.0001)
        self.assertAlmostEqual(result['density_kg_m3'], 1.225055451321)
        self.assertEqual(left['axial thrust (lbf)']['printed'], '4520.48')
        self.assertAlmostEqual(left['axial thrust (lbf)']['difference'], 0, delta=.5)
        self.assertIsNone(left['iterated total inflow ratio']['calculated'])
        self.assertEqual(left['blade CD']['printed'], '0.015399')
        self.assertIsNone(left['blade CD']['calculated'])
        self.assertIn('blade alpha_r', left['blade CD']['reason'])
        self.assertEqual(left['operating coning (deg)']['printed'], '2.2096')
        self.assertIsNone(left['operating coning (deg)']['calculated'])
        self.assertIn('axial thrust T', left['operating coning (deg)']['reason'])
        self.assertIsNone(left['mast H (lbf)']['calculated'])
        self.assertIsNone(left['mast Y (lbf)']['calculated'])
        self.assertIsNone(left['C_RF']['printed'])
        self.assertGreater(left['C_RF']['calculated'], left['CT']['calculated'])

        report_geometry = benchmark['evaluate_xv15_trim_benchmark'](
            self.aircraft, tmpe.XV15RotorInputs, tmpe.XV15RotorOperatingPoint, tmpe.XV15InPlaneState,
            tmpe.calculate_xv15_rotor_flow, None, 'Mast cant unresolved',
            blade_inputs=tmpe.xv15_gtrs_blade_inputs(self.aircraft), use_report_geometry=True,
        )
        self.assertEqual(report_geometry['radius_m'], 3.81)
        self.assertEqual(report_geometry['radius_source'], 'NASA CR-166536 p. B-16')
        report_rows = {row['quantity']: row for row in report_geometry['rows'] if row['side'] == 'left'}
        for quantity in ('advance ratio', 'total inflow ratio', 'mast H (lbf)', 'mast Y (lbf)'):
            self.assertIsNone(report_rows[quantity]['calculated'])
            self.assertTrue(report_rows[quantity]['reason'])

    def test_illustrative_flow_advances_only_with_wing_table_coverage(self):
        result = self.transition(pitch_attitude_deg=10, illustrative_rotor_flow=True)
        self.assertEqual(result['status'], 'CALCULATED')
        self.assertEqual(result['elapsed_s'], .2)
        first = result['rows'][0]
        self.assertEqual(first['left_rotor_h_n'], 0)
        self.assertEqual(first['right_rotor_y_n'], 0)
        self.assertIn('ASSUMED', first['left_rotor_h_status'])
        self.assertIn('ASSUMED', first['right_rotor_y_status'])
        self.assertIsNotNone(first['lift_n'])
        self.assertEqual(first['aero_validation'], 'UNVALIDATED')

        self.environment.windspeed = 200
        no_coverage = self.transition(pitch_attitude_deg=10, illustrative_rotor_flow=True)
        self.assertEqual(no_coverage['elapsed_s'], 0)
        row = no_coverage['rows'][0]
        self.assertIsNotNone(row['wing_alpha_deg'])
        self.assertIsNone(row['cl'])
        self.assertIsNone(row['cd'])
        self.assertIsNone(row['net_up_n'])
        self.assertEqual(row['wing_pylon_lookup_status'], 'UNAVAILABLE / COVERAGE CHECK FAILED')
        self.assertIn('Mach outside supported bands', no_coverage['reason'])
        self.assertIn('flap 0° and flaperon 0°', row['cl_lookup_reason'])
        self.assertIn('requested mast 0 deg', row['cd_lookup_reason'])

        self.assertIsNotNone(self.polar.evaluate(60, 0, .05)[0])
        coefficients, reason = self.polar.evaluate(60, 4, .05)
        self.assertIsNone(coefficients)
        self.assertIn('defined AoA span', reason)

    def test_complete_mast_force_components_feed_wing_correction(self):
        left = tmpe.XV15RotorOperatingPoint(565, 30000, 3000, -4000)
        right = tmpe.XV15RotorOperatingPoint(565, 31000, -5000, 2000)
        inputs = tmpe.XV15RotorInputs('Synthetic force and flow test', body_velocity_mps=(5, 0, 0),
                                      body_rates_rad_s=(0, 0, 0), lateral_mast_tilt_deg=1,
                                      left=left, right=right)
        result = self.transition(pitch_attitude_deg=10, rotor_flow_provider=lambda *_: inputs)
        first = result['rows'][0]
        radius = 3.81
        tip_speed = (565 * math.tau / 60) * radius
        denominator = self.environment.air_density * math.pi * radius**2 * tip_speed**2
        coefficients = [math.hypot(point.t_n, point.h_n, point.y_n) / denominator for point in (left, right)]
        self.assertAlmostEqual(first['c_rf_left'], coefficients[0])
        self.assertAlmostEqual(first['c_rf_right'], coefficients[1])
        self.assertAlmostEqual(first['left_rotor_body_forward_force_n'], -left.h_n)
        cant = math.radians(1)
        self.assertAlmostEqual(first['left_rotor_body_down_force_n'],
                               -left.t_n * math.cos(cant) + left.y_n * math.sin(cant))
        self.assertIsNone(first['left_rotor_cg_pitch_arm_moment_nm'])
        correction = .26 * .0806 * sum(coefficients) / .15**2
        self.assertAlmostEqual(first['rotor_flow_correction_rad'], correction)
        self.assertAlmostEqual(first['wing_alpha_rad'], first['fuselage_alpha_rad'] - correction)
        self.assertIsNotNone(first['total_rotor_body_forward_force_n'])
        self.assertIsNone(first['total_body_fx_n'])
        self.assertEqual(result['force_advanced_axes'], ())

    def test_per_rotor_hub_axes_and_speed_with_nonzero_body_rates(self):
        point = tmpe.XV15RotorOperatingPoint(565, 30000, 3000, -4000)
        inputs = tmpe.XV15RotorInputs('Synthetic signed-offset test', body_velocity_mps=(5, 1, 2),
                                      body_rates_rad_s=(.1, .2, .3), lateral_mast_tilt_deg=0,
                                      left=point, right=point,
                                      left_hub_offset_body_m=(2, -3, -1),
                                      right_hub_offset_body_m=(3, 4, -2))
        _, row, missing = tmpe.calculate_xv15_rotor_flow(
            inputs, self.aircraft, None, None, None, None, 1.225, rotor_mast_angles_deg=(0, 90))
        self.assertEqual(missing, [])
        omega = 565 * math.tau / 60
        radius = 3.81
        for side, body, mast, effective in (
            ('left', (5.7, 1.7, 1.3), (5.7, -1.7, 1.3), omega + .3),
            ('right', (3.4, 2.1, 1.8), (1.8, 2.1, -3.4), omega + .1),
        ):
            for frame, values in (('body', body), ('mast', mast)):
                for axis, value in zip(('u', 'v', 'w'), values):
                    self.assertAlmostEqual(row[f'{side}_hub_{axis}_{frame}_mps'], value)
            self.assertAlmostEqual(row[f'{side}_rotor_omega_effective_rad_s'], effective)
            self.assertAlmostEqual(row[f'mu_{side}'], math.hypot(*mast[:2]) / (effective * radius))
            denominator = 1.225 * math.pi * radius**2 * (effective * radius)**2
            self.assertAlmostEqual(row[f'c_rf_{side}'], math.hypot(30000, 3000, 4000) / denominator)
        self.assertEqual(row['left_rotor_body_forward_force_n'], -3000)
        self.assertEqual(row['left_rotor_body_right_force_n'], 4000)
        self.assertEqual(row['left_rotor_body_down_force_n'], -30000)
        self.assertEqual(row['left_rotor_cg_roll_arm_moment_nm'], 94000)
        self.assertEqual(row['left_rotor_cg_pitch_arm_moment_nm'], 63000)
        self.assertEqual(row['left_rotor_cg_yaw_arm_moment_nm'], -1000)
        self.assertEqual(row['right_rotor_body_forward_force_n'], 30000)
        self.assertEqual(row['right_rotor_body_right_force_n'], -4000)
        self.assertEqual(row['right_rotor_body_down_force_n'], -3000)
        self.assertEqual(row['right_rotor_cg_roll_arm_moment_nm'], -20000)
        self.assertEqual(row['right_rotor_cg_pitch_arm_moment_nm'], -51000)
        self.assertEqual(row['right_rotor_cg_yaw_arm_moment_nm'], -132000)

    def test_per_rotor_load_projection_preserves_independent_components(self):
        point = tmpe.XV15RotorOperatingPoint(t_n=10_000, y_n=200)
        inputs = tmpe.XV15RotorInputs(
            'Synthetic load projection fixture', lateral_mast_tilt_deg=0, left=point, right=point,
            left_hub_offset_body_m=(None, 0, -2),
        )
        _, row, _ = tmpe.calculate_xv15_rotor_flow(
            inputs, self.aircraft, 0, None, None, None, 1.225)
        self.assertIsNone(row['left_rotor_body_forward_force_n'])
        self.assertIn('mast H', row['left_rotor_body_forward_force_n_reason'])
        self.assertEqual(row['left_rotor_body_right_force_n'], -200)
        self.assertEqual(row['left_rotor_body_down_force_n'], -10_000)
        self.assertEqual(row['left_rotor_cg_roll_arm_moment_nm'], -400)
        self.assertIsNone(row['left_rotor_cg_yaw_arm_moment_nm'])
        self.assertIn('CG-to-hub body x', row['left_rotor_cg_yaw_arm_moment_nm_reason'])

    def test_axial_hub_flow_and_tip_mach_do_not_require_in_plane_velocity(self):
        point = tmpe.XV15RotorOperatingPoint(rpm=565, t_n=10_000)
        inputs = tmpe.XV15RotorInputs(
            'Synthetic partial hub flow fixture', body_velocity_mps=(None, None, -10),
            body_rates_rad_s=(0, 0, 0), lateral_mast_tilt_deg=0, left=point, right=point,
        )
        _, row, _ = tmpe.calculate_xv15_rotor_flow(
            inputs, self.aircraft, 0, None, None, None, 1.225, temperature_c=15,
            cg_airspeed_mps=30,
        )
        self.assertEqual(row['left_hub_velocity_status'], 'PARTIAL')
        self.assertEqual(row['left_hub_w_mast_mps'], -10)
        self.assertIsNone(row['left_wind_azimuth_rad'])
        self.assertIsNone(row['mu_left'])
        self.assertAlmostEqual(row['left_in_plane_lambda_zero'], 10 / (565 * math.tau / 60 * 3.81))
        self.assertEqual(row['rotor_cg_airspeed_mps'], 30)
        self.assertIsNotNone(row['left_rotor_tip_mach'])

    def test_tip_mach_report_distinguishes_shaft_from_advancing_value(self):
        point = tmpe.XV15RotorOperatingPoint(rpm=565)
        inputs = tmpe.XV15RotorInputs(
            'Tip Mach test fixture', body_rates_rad_s=(0, 0, 0), left=point, right=point,
        )
        # CG airspeed and mast angle from the archived 10 s Phase 2 evaluation.
        _, row, _ = tmpe.calculate_xv15_rotor_flow(
            inputs, self.aircraft, 90, None, None, None, 1.225, temperature_c=15,
            cg_airspeed_mps=177.44110603826564,
        )
        self.assertAlmostEqual(row['left_rotor_tip_mach'], .8430483394, places=9)
        row.update(phase2_time_s=10, temperature_c=15)
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            tmpe.report_tip_mach(row, evaluated=True)
        report = output.getvalue()
        self.assertIn('M_tip = ΩR/a', report)
        self.assertIn('Aircraft airspeed Vₜ — 177.4411 m/s', report)
        self.assertIn('340.2923 m/s', report)
        self.assertRegex(report, r'Rotational-only tip Mach +0\.662445 +0\.662445')
        self.assertRegex(report, r'Combined tip Mach estimate +0\.843048 +0\.843048')

    def test_combined_tip_mach_uses_nasa_mast_angle_and_air_relative_speed(self):
        point = tmpe.XV15RotorOperatingPoint(rpm=565)
        inputs = tmpe.XV15RotorInputs(
            'Tip Mach fixture', body_rates_rad_s=(0, 0, 0), left=point, right=point,
        )
        shaft_tip_speed = (565 * 2 * math.pi / 60) * (25 * .3048 / 2)
        sound_speed = math.sqrt(1.4 * 287.05 * 288.15)
        airspeed = 40
        for mast, expected_speed in (
            (0, shaft_tip_speed + airspeed),
            (45, math.sqrt(shaft_tip_speed**2 + airspeed**2 + math.sqrt(2) * shaft_tip_speed * airspeed)),
            (90, math.hypot(shaft_tip_speed, airspeed)),
        ):
            with self.subTest(mast=mast):
                _, row, _ = tmpe.calculate_xv15_rotor_flow(
                    inputs, self.aircraft, mast, None, None, None, 1.225,
                    temperature_c=15, cg_airspeed_mps=airspeed,
                )
                self.assertAlmostEqual(row['left_rotor_shaft_tip_speed_mps'], shaft_tip_speed)
                self.assertAlmostEqual(row['left_rotor_tip_mach'], expected_speed / sound_speed)
        _, hover, _ = tmpe.calculate_xv15_rotor_flow(
            inputs, self.aircraft, 0, None, None, None, 1.225, temperature_c=15, cg_airspeed_mps=0,
        )
        self.assertAlmostEqual(hover['left_rotor_tip_mach'], shaft_tip_speed / sound_speed)

    def test_wind_azimuth_uses_mirrored_hub_flow_and_preserves_undefined_direction(self):
        point = tmpe.XV15RotorOperatingPoint(rpm=565)
        inputs = tmpe.XV15RotorInputs('Synthetic rotor kinematics', body_velocity_mps=(-4, 3, 0),
                                      body_rates_rad_s=(.1, .2, 0), lateral_mast_tilt_deg=0,
                                      hub_offsets_m=(0, 0, 0), left=point, right=point)
        _, row, _ = tmpe.calculate_xv15_rotor_flow(inputs, self.aircraft, 0, None, None, None, 1.225)
        omega = 565 * math.tau / 60
        for side, sign in (('left', -1), ('right', 1)):
            self.assertAlmostEqual(row[f'{side}_wind_azimuth_rad'], math.atan2(sign * 3, -4))
            self.assertAlmostEqual(row[f'{side}_wind_mast_p_hat'], sign * .04 / omega)
            self.assertAlmostEqual(row[f'{side}_wind_mast_q_hat'], -.22 / omega)
            self.assertEqual(row[f'{side}_wind_azimuth_status'], 'CALCULATED')
            self.assertIsNone(row[f'{side}_rotor_h_bar_n'])
            self.assertIn('induced inflow ratio lambda_i', row[f'{side}_nasa_in_plane_missing_inputs'])

        axial = tmpe.replace(inputs, body_velocity_mps=(0, 0, -2))
        _, row, _ = tmpe.calculate_xv15_rotor_flow(axial, self.aircraft, 0, None, None, None, 1.225)
        self.assertIsNone(row['left_wind_azimuth_rad'])
        self.assertEqual(row['mu_left'], 0)
        self.assertAlmostEqual(row['left_in_plane_lambda_zero'], 2 / (omega * 3.81))

    def test_induced_inflow_audits_missing_factors_and_accepts_sourced_inflow(self):
        state = tmpe.XV15InPlaneState(
            source='Synthetic inflow fixture', tip_loss_factor=.9, ground_effect_factor=.8,
            washout=.25, side_by_side_factor=.05,
        )
        thrust, dn, mu, lambda_zero = 20, 1000, .18, .04

        def evaluate(operating_state):
            audit = dict(in_plane_dn_n=dn)
            tmpe.resolve_xv15_induced_inflow(operating_state, audit, thrust=thrust, mu=mu, lambda_zero=lambda_zero)
            return audit

        audit = evaluate(state)
        self.assertIsNone(audit['in_plane_induced_iteration_count'])
        self.assertIn('X_SF', audit['in_plane_tandem_factor_reason'])
        self.assertIn('Missing or invalid: X_SF', audit['in_plane_induced_convergence_reason'])

        audit = evaluate(tmpe.replace(state, tandem_factor=0))
        self.assertEqual(audit['in_plane_tandem_factor'], 0)

        measured = evaluate(tmpe.replace(state, tandem_factor=0, induced_inflow=.03))
        self.assertEqual(measured['in_plane_induced_inflow'], .03)
        self.assertEqual(measured['in_plane_induced_convergence_status'], 'PROVIDED / NOT ITERATED')
        self.assertIsNone(measured['in_plane_induced_iteration_count'])
        inflow, iterations, status, _ = tmpe.calculate_xv15_induced_inflow(
            thrust_n=thrust, dn_n=dn, mu=mu, lambda_zero=lambda_zero, tip_loss_factor=state.tip_loss_factor,
            ground_effect_factor=state.ground_effect_factor, washout=state.washout,
            side_by_side_factor=state.side_by_side_factor, tandem_factor=0,
        )
        self.assertEqual(status, 'CONVERGED')
        self.assertGreater(iterations, 0)
        self.assertEqual(audit['in_plane_induced_convergence_status'], status)
        self.assertEqual(audit['in_plane_induced_iteration_count'], iterations)
        self.assertAlmostEqual(audit['in_plane_induced_inflow'], inflow)
        total = lambda_zero + inflow
        q3 = thrust / (2 * state.tip_loss_factor**2 * dn)
        q5 = .6 * q3**1.5 / (q3 + 8 * mu**2)
        denominator = (math.sqrt(mu**2 + .866 * total**2) + q5 * (q3 + (8 / 3) * total**2) /
                       (q3 + 8 * total**2))
        ground_multiplier = 1 - (1 - state.ground_effect_factor) * state.washout
        expected = q3 * ground_multiplier * (1 + state.side_by_side_factor) / denominator
        self.assertAlmostEqual(inflow, expected, delta=.0001 + .001 * abs(inflow))

    def test_flapping_step_uses_sourced_prior_and_matches_frozen_matrix(self):
        state = tmpe.XV15InPlaneState(
            source='Synthetic flapping fixture', flapping_c_matrix=(2, -1, 1, 3),
            flapping_a_matrix=(4, 2, -2, 3), flapping_forcing_nm=(.75, 4.875),
            flapping_prior_rad=(.125, -.25), flapping_step_s=.25,
        )
        derived, audit = {}, {}
        tmpe.resolve_xv15_flapping(tmpe.replace(state, flapping_prior_rad=None), derived, audit,
                                  force_status='CALCULATED')
        self.assertEqual(derived, {})
        self.assertIn('prior_a_bar1', audit['in_plane_integrated_a_bar1_rad_reason'])

        derived, audit = {}, {}
        tmpe.resolve_xv15_flapping(state, derived, audit, force_status='CALCULATED', xi=math.pi / 2)
        # (C + dt A) @ (.25, .125) equals C @ (.125, -.25) + dt B.
        self.assertEqual(derived['longitudinal_flap_rad'], .25)
        self.assertEqual(derived['lateral_flap_rad'], .125)
        self.assertEqual(audit['in_plane_integrated_a_bar1_rad_status'], 'CALCULATED')
        self.assertIn('Synthetic flapping fixture', audit['in_plane_prior_a_bar1_source'])
        self.assertAlmostEqual(audit['in_plane_a_bar1_rate_rad_s'], 8.125 / 7)
        self.assertAlmostEqual(audit['in_plane_b_bar1_rate_rad_s'], 11 / 7)
        self.assertAlmostEqual(audit['in_plane_mast_a1_rad'], .125)
        self.assertAlmostEqual(audit['in_plane_mast_b1_rad'], -.25)

    def test_blade_performance_requires_matching_inputs_and_uses_effective_speed(self):
        state = tmpe.XV15InPlaneState(
            source='Synthetic Appendix A equation fixture', blade_lift_a0=5, blade_lift_a1=2, blade_lift_a2=1,
            root_collective_rad=0, twist_terms_n1=(.1, .2, .3, .4), blade_flapping_inertia_kg_m2=100,
            coning_hub_spring_nm_per_rad=12_000,
        )
        derived, audit = tmpe.calculate_xv15_blade_performance(
            state, mu=.2, tip_mach=.6, mast_angle_deg=30, density=1.2, radius=4, tip_speed=200,
            solidity=.09, blade_count=3, thrust_n=30_000, omega_effective=50,
            precone_rad=.04, precone_source='Synthetic precone fixture',
        )
        expected_slope = (5 + .2 * (2 - .2)) / math.sqrt(1 - (.75 * .6)**2 * .5)
        self.assertAlmostEqual(derived['lift_slope_per_rad'], expected_slope)
        self.assertAlmostEqual(audit['in_plane_q6_n'], .5 * .09 * expected_slope * audit['in_plane_dn_n'])
        self.assertAlmostEqual(derived['cs1'], .6)
        self.assertAlmostEqual(derived['cc1'], -.2)
        self.assertEqual(audit['in_plane_precone_rad'], .04)
        self.assertAlmostEqual(derived['coning_rad'], (.75 * 4 * (30_000 / 3) + 12_000 * .04) /
                               (100 * 50**2 + 12_000))
        self.assertIsNone(audit['in_plane_derived_cdf'])
        self.assertIn('delta_2', audit['in_plane_blade_cd_reason'])

    def test_in_plane_rotation_uses_only_nonzero_terms_and_preserves_supplied_forces(self):
        state = tmpe.XV15InPlaneState(
            source='Synthetic software test in NASA local rotor coordinates', lift_slope_per_rad=5,
            cs0=0, cs1=0, cs2=.4, cc1=.2, cc2=0, h_lambda_coefficient=.3, profile_drag_factor=.05,
            induced_inflow=.1, inflow_distribution=2, coning_rad=0,
            longitudinal_flap_rad=.2, lateral_flap_rad=.3,
            lateral_cyclic_mast_rad=0, longitudinal_cyclic_mast_rad=0,
        )
        point = tmpe.XV15RotorOperatingPoint(565, 123, in_plane_state=state)
        inputs = tmpe.XV15RotorInputs('Synthetic rotor kinematics', body_velocity_mps=(0, 4, -2),
                                      body_rates_rad_s=(0, 0, 0), lateral_mast_tilt_deg=0, left=point, right=point)
        _, row, _ = tmpe.calculate_xv15_rotor_flow(inputs, self.aircraft, 0, None, None, None, 1.225)
        radius = 3.81
        tip_speed = 565 * math.tau / 60 * radius
        denominator = 1.225 * math.pi * radius**2 * tip_speed**2
        solidity = 3 * (14 * .0254) / (math.pi * radius)
        scale = .5 * solidity * 5 * denominator
        inflow = .1 + 2 / tip_speed
        coupling = math.tan(math.radians(-15))
        expected_y_bar = scale * (.4 * (.3 - 2 * .2 / 3) - .2 * inflow * 1.5 * (.3 - 8 * .2 / 9)
                                  - coupling * (.02 * inflow + (16 / 225) * inflow**2))
        for side, sign in (('left', -1), ('right', 1)):
            self.assertIsNone(row[f'{side}_rotor_h_bar_n'])
            self.assertAlmostEqual(row[f'{side}_rotor_y_bar_n'], expected_y_bar)
            self.assertAlmostEqual(row[f'{side}_rotor_h_n'], sign * expected_y_bar)
            self.assertIsNone(row[f'{side}_rotor_y_n'])
            self.assertEqual(row[f'{side}_rotor_t_n'], 123)
            self.assertIsNone(row[f'c_rf_{side}'])
            self.assertIn('A-30', row[f'{side}_rotor_h_bar_n_reason'])
            self.assertIn('C₁R/L', row[f'{side}_rotor_h_bar_n_reason'])

        supplied = tmpe.replace(point, h_n=0, in_plane_force_source='Synthetic supplied H fixture')
        aligned = tmpe.replace(inputs, body_velocity_mps=(4, 0, -2), left=supplied, right=supplied)
        _, row, missing = tmpe.calculate_xv15_rotor_flow(aligned, self.aircraft, 0, None, None, None, 1.225)
        self.assertEqual(missing, [])
        self.assertEqual(row['left_rotor_h_n'], 0)
        self.assertEqual(row['left_rotor_h_source'], 'Synthetic supplied H fixture')
        self.assertAlmostEqual(row['left_rotor_y_n'], expected_y_bar)
        self.assertAlmostEqual(row['c_rf_left'], math.hypot(123, expected_y_bar) / denominator)

        near_aligned = tmpe.replace(aligned, body_velocity_mps=(4, 1e-8, -2))
        _, row, _ = tmpe.calculate_xv15_rotor_flow(near_aligned, self.aircraft, 0, None, None, None, 1.225)
        self.assertIsNone(row['left_rotor_y_n'])
        self.assertIsNone(row['c_rf_left'])

    def test_cli_preflight_audit_records_default_provenance_and_blank_hover_ct(self):
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as folder:
            audit_path = Path(folder) / 'preflight.csv'
            with patch('builtins.input', side_effect=['', '5', '', '', '', '', '15', '15']):
                with contextlib.redirect_stdout(output):
                    tmpe.main(['--verbose', '--duration', '1', '--transition-duration', '1', '--transition-strict',
                               '--transition-audit', str(audit_path)])
            with audit_path.open(newline='') as stream:
                row, = csv.DictReader(stream)
        self.assertEqual(row['audit_record'], 'PREFLIGHT ONLY')
        self.assertEqual(row['air_density_status'], 'DEFAULTED')
        self.assertEqual(row['wind_speed_status'], 'USER-PRESCRIBED')
        self.assertEqual(row['rotor_model_status'], 'DEFAULTED')
        self.assertEqual(float(row['left_rotor_rpm']), 565)
        self.assertEqual(row['left_rotor_rpm_status'], 'XML-SOURCED / HELD FIXED')
        self.assertEqual(float(row['left_collective_input_deg']), 15)
        self.assertEqual(row['left_thrust_coefficient'], '')
        self.assertEqual(row['left_cr177436_hover_ct'], '')
        self.assertEqual(row['left_hub_u_body_mps'], '')
        self.assertEqual(row['mu_left'], '')
        self.assertIn('INPUTS AND ASSUMPTIONS', output.getvalue())
        self.assertIn('Ames recorded collective is suitable for curve shape only', output.getvalue())


class TimedTransitionTests(unittest.TestCase):
    def polar(self, content='alpha_deg,cl,cd\n-180,0.5,0.25\n180,0.5,0.25\n', source=None):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'polar.csv'
            path.write_text(content)
            return tmpe.TransitionPolar.load(path, source)

    def test_polar_interpolation_and_validation(self):
        polar = self.polar('alpha_deg,cl,cd\n-10,-1,0.2\n10,1,0.4\n', 'table reference')
        self.assertEqual(polar.coefficients(-10), (-1, .2))
        self.assertAlmostEqual(polar.coefficients(0)[0], 0)
        self.assertAlmostEqual(polar.coefficients(0)[1], .3)
        self.assertEqual(polar.coefficients(10), (1, .4))
        self.assertIsNone(polar.coefficients(-10.01))
        self.assertIsNone(polar.coefficients(10.01))
        self.assertEqual(polar.status, 'USER-SUPPLIED / UNVALIDATED')
        self.assertEqual(polar.user_source, 'table reference')
        for content in (
            'alpha_rad,cl,cd\n-1,1,0.2\n1,1,0.2\n',
            'alpha_deg,cl,cd\n1,1,0.2\n1,1,0.2\n',
            'alpha_deg,cl,cd\n1,1,0.2\n0,1,0.2\n',
            'alpha_deg,cl,cd\n0,1,0.2\n1,1,-0.2\n',
            'alpha_deg,cl,cd\n0,1,0.2\n1,nan,0.2\n',
            'alpha_deg,cl,cd\n0,1,0.2\n',
        ):
            with self.subTest(content=content), self.assertRaises(ValueError):
                self.polar(content)

    def synthetic_takeoff(self):
        aircraft = tmpe.Aircraft()
        aircraft.wing_area_ft2 = 1
        aircraft.wing_incidence_deg = 0
        takeoff = tmpe.simulate_takeoff(
            aircraft, tmpe.Environment(), duration_s=1, force_provider=lambda *_: {
                'left_proprotor_thrust_n': 50000, 'right_proprotor_thrust_n': 50000,
                'other_vertical_force_n': 0,
            },
        )
        # A hand-checkable airborne handoff with a (3, 4) m/s relative wind vector.
        takeoff.update(takeoff_mass_kg=10)
        takeoff['motion'].update(height_agl_m=20, vertical_velocity_mps=4)
        takeoff['left']['value'] = takeoff['left_proprotor_thrust_n'] = 50
        takeoff['right']['value'] = takeoff['right_proprotor_thrust_n'] = 60
        return aircraft, takeoff

    def test_hand_calculated_forces_and_state_integration(self):
        aircraft, takeoff = self.synthetic_takeoff()
        self.assertAlmostEqual(aircraft.wing_area_m2, 0.09290304)
        aircraft.wing_area_ft2 = 2 / 0.09290304
        env = tmpe.Environment(windspeed=3, winddirection=0, air_density=2)
        result = tmpe.simulate_transition(takeoff, aircraft, env, self.polar(), .25, .1, (0, 45))
        first, *_, final = result['rows']
        for key, expected in (
            ('wind_forward_mps', -3), ('air_forward_mps', 3), ('air_up_mps', 4),
            ('airspeed_mps', 5), ('alpha_deg', -53.13010235415598), ('q_pa', 25),
            ('lift_n', 25), ('drag_n', 12.5), ('wing_forward_n', -27.5), ('wing_up_n', 5),
            ('total_rotor_forward_n', 0), ('total_rotor_up_n', 110), ('aircraft_weight_n', 98.0665),
            ('net_forward_n', -27.5), ('net_up_n', 16.9335),
            ('forward_acceleration_mps2', -2.75), ('vertical_acceleration_mps2', 1.69335),
        ):
            self.assertAlmostEqual(first[key], expected)
        self.assertEqual(first['aero_status'], 'USER-SUPPLIED / UNVALIDATED')
        self.assertAlmostEqual(result['rows'][1]['height_agl_m'], 20 + .4 + .00846675)
        self.assertAlmostEqual(result['rows'][1]['forward_velocity_mps'], -.275)
        self.assertAlmostEqual(result['rows'][1]['forward_distance_m'], -.01375)
        self.assertEqual([row['phase2_time_s'] for row in result['rows']], [0, .1, .2, .25])
        self.assertEqual(final['simulation_time_s'], 1.25)
        self.assertEqual(result['status'], 'CALCULATED')
        self.assertAlmostEqual(final['left_rotor_forward_n'], 50)
        self.assertAlmostEqual(final['left_rotor_up_n'], 0)
        self.assertAlmostEqual(final['right_rotor_forward_n'], 60 / math.sqrt(2))
        self.assertAlmostEqual(final['right_rotor_up_n'], 60 / math.sqrt(2))

    def test_unavailable_inputs_and_ground_contact(self):
        aircraft, takeoff = self.synthetic_takeoff()
        env = tmpe.Environment(windspeed=3, winddirection=180, air_density=2)
        narrow = self.polar('alpha_deg,cl,cd\n-1,1,0.2\n1,1,0.2\n')
        result = tmpe.simulate_transition(takeoff, aircraft, env, narrow, 1, .1, (0, 0))
        self.assertAlmostEqual(result['rows'][0]['air_forward_mps'], -3)
        self.assertEqual(result['elapsed_s'], 0)
        self.assertIsNone(result['rows'][0]['net_forward_n'])
        self.assertIn('outside table', result['reason'])
        no_polar = tmpe.simulate_transition(takeoff, aircraft, env, None, 1, .1, (0, 0))
        self.assertEqual(no_polar['status'], 'CALCULATED')
        first = no_polar['rows'][0]
        q_area = 25 * aircraft.wing_area_m2
        self.assertAlmostEqual(first['lift_n'], q_area * .50)
        self.assertAlmostEqual(first['drag_n'], q_area * .08)
        self.assertAlmostEqual(first['net_forward_n'], -q_area * .08)
        self.assertAlmostEqual(first['net_up_n'], 110 + q_area * .50 - 10 * tmpe.G)
        self.assertAlmostEqual(no_polar['rows'][1]['left_nacelle_deg'], 81)
        self.assertEqual(no_polar['rows'][-1]['left_nacelle_deg'], 0)
        with patch.object(aircraft, 'wing_area_ft2', None):
            missing = tmpe.simulate_transition(takeoff, aircraft, env, None, 1, .1, (0, 0))
        self.assertIn('Wing reference area', missing['reason'])
        self.assertIsNone(missing['rows'][0]['lift_n'])

        takeoff['motion'].update(height_agl_m=1, vertical_velocity_mps=-2)
        env.windspeed = 0
        zero_load_polar = self.polar('alpha_deg,cl,cd\n-180,0,0\n180,0,0\n')
        result = tmpe.simulate_transition(takeoff, aircraft, env, zero_load_polar, 2, 1, (0, 0))
        self.assertEqual(result['status'], 'GROUND CONTACT')
        # 1 - 2t + 0.5(11 - g)t² = 0 at first contact.
        expected = 2 / (2 + math.sqrt(4 - 2 * (11 - tmpe.G)))
        self.assertAlmostEqual(result['elapsed_s'], expected)
        self.assertEqual(result['rows'][-1]['height_agl_m'], 0)

        takeoff['motion'].update(height_agl_m=0, takeoff_status='GROUNDED')
        result = tmpe.simulate_transition(takeoff, aircraft, env, narrow, 1, .1, (0, 0))
        self.assertIn('Phase 1 ended GROUNDED', result['reason'])
        self.assertEqual(result['rows'], [])

    def test_cli_independent_durations_and_audit_csv(self):
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as directory:
            polar_path = Path(directory) / 'polar.csv'
            polar_path.write_text('alpha_deg,cl,cd\n-180,0.5,0.25\n180,0.5,0.25\n')
            audit = Path(directory) / 'audit.csv'
            flags = ['--rotor-model', 'prototype-fixed-ct', '--transition-aero', 'user', '--transition-polar', str(polar_path),
                     '--transition-force-demo', '--transition-start-height-m', '20',
                     '--transition-start-velocity', '15:0:0',
                     '--transition-audit', str(audit), '--conversion-duration', '3.17', '--transition-end', '45:90',
                     '--dt', '.01', '--polar-source', 'Pilot notes']
            with patch('builtins.input', side_effect=['', '', '0', '', '', '-1', '5', 'inf', '.25']) as prompts:
                with contextlib.redirect_stdout(output):
                    tmpe.main(flags)
            self.assertIn('Phase 1 takeoff duration (s)', prompts.call_args_list[5].args[0])
            self.assertIn('Phase 2 forward-flight duration (s)', prompts.call_args_list[7].args[0])
            self.assertEqual(prompts.call_count, 9)
            with audit.open(newline='') as stream:
                rows = list(csv.DictReader(stream))
            with (Path(directory) / 'audit_reports' / 'stage2_checkpoints.csv').open(newline='') as stream:
                final_checkpoint = list(csv.DictReader(stream))[-1]
            report_files = {file.relative_to(directory).as_posix() for file in Path(directory).rglob('*.csv')}
            self.assertEqual(report_files, {'audit.csv', 'polar.csv', 'audit_reports/stage2_checkpoints.csv',
                                           'audit_reports/stage2_blockers.csv', 'audit_reports/stage2_rotors.csv',
                                           'audit_reports/stage2_aero.csv'})
        self.assertIn('Phase 1 elapsed: 5 / 5 s', output.getvalue())
        self.assertIn('Forward-flight elapsed — 0.25 / 0.25 s', output.getvalue())
        self.assertIn('Conversion elapsed — 3.17 / 3.17 s (COMPLETED)', output.getvalue())
        self.assertEqual({(float(row['left_nacelle_deg']), float(row['right_nacelle_deg'])) for row in rows},
                         {(45, 90)})
        self.assertEqual(float(rows[0]['phase2_time_s']), 0)
        self.assertAlmostEqual(float(rows[0]['simulation_time_s']), 8.17)
        self.assertAlmostEqual(float(rows[-1]['simulation_time_s']), 8.42)
        self.assertEqual(rows[0]['conversion_status'], 'COMPLETED')
        self.assertEqual(float(rows[0]['conversion_elapsed_s']), 3.17)
        self.assertIn('ILLUSTRATIVE', rows[-1]['left_rotor_calibration'])
        self.assertEqual(rows[-1]['aero_status'], 'USER-SUPPLIED / UNVALIDATED')
        self.assertEqual(rows[-1]['aero_user_source'], 'Pilot notes')
        self.assertEqual(rows[-1]['aero_validation'], 'UNVALIDATED')
        self.assertEqual(rows[-1]['trajectory_status'], 'ILLUSTRATIVE / SOFTWARE-TEST ONLY')
        self.assertEqual(rows[-1]['phase2_mode_source'], '--transition-force-demo')
        self.assertEqual(rows[-1]['aircraft_transition_status'], 'UNAVAILABLE')
        self.assertEqual(final_checkpoint['phase1_axial_projection_role'], 'ILLUSTRATIVE MOTION INPUT')
        self.assertIn('held from Phase 1', final_checkpoint['selected_ct_application'])
        self.assertIn('ILLUSTRATIVE', final_checkpoint['left_rotor_calibration'])
        self.assertEqual((float(final_checkpoint['cl']), float(final_checkpoint['cd'])), (.5, .25))
        self.assertEqual(final_checkpoint['aero_source'], str(polar_path))
        self.assertEqual(final_checkpoint['aero_validation'], 'UNVALIDATED')
        self.assertEqual(len(rows), 26)
        report = output.getvalue()
        headings = ('RUN SUMMARY', 'PHASE 1 — HELICOPTER TAKEOFF', 'PHASE 2 — FORWARD FLIGHT', 'RUN STATUS',
                    'WHAT ADVANCED', 'PHYSICS DATA STILL MISSING', 'PHASE 2 CHECKPOINTS',
                    'CSV OUTPUTS', 'FINAL STATE — PHASE 2')
        positions = [report.index(heading) for heading in headings]
        self.assertEqual(positions, sorted(positions))
        self.assertIn('forward; vertical', rows[-1]['force_advanced_axes'])
        self.assertIn('Axial T is held per rotor from Phase 1', rows[-1]['phase2_assumptions'])
        self.assertNotIn('Phase 2 assumptions', report)
        self.assertIn('Source metadata — Pilot notes', report)
        missing = report.split('PHYSICS DATA STILL MISSING\n', 1)[1].split('PHASE 2 CHECKPOINTS', 1)[0]
        self.assertIn('First active blocker — ', missing)
        self.assertNotIn('Surface deflection histories', missing)

    def test_cli_kinematic_advances_prescribed_schedule_with_missing_forces(self):
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as directory:
            audit = Path(directory) / 'audit.csv'
            flags = ['--rotor-model', 'unsupported', '--duration', '1', '--transition-duration', '.25',
                     '--transition-kinematic', '25:3:1', '--transition-start-height-m', '20',
                     '--transition-start', '70:80', '--transition-end', '35:45', '--transition-audit', str(audit)]
            with patch('builtins.input', side_effect=[''] * 5) as prompts, contextlib.redirect_stdout(output):
                tmpe.main(flags)
            with audit.open(newline='') as stream:
                final = list(csv.DictReader(stream))[-1]
        self.assertEqual(prompts.call_count, 5)
        report = output.getvalue()
        self.assertIn('Phase 2 — PRESCRIBED / COMPLETED', report)
        self.assertIn('Forward-flight elapsed — 0.25 / 0.25 s', report)
        self.assertIn('Axes advanced — forward, right and up (position)', report)
        self.assertNotIn('STRICT-MODE GATE', report)
        self.assertEqual(final['phase2_mode_source'], '--transition-kinematic')
        self.assertEqual(final['body_velocity_mode'], 'CALCULATE')
        self.assertEqual(final['phase2_motion_mode'], 'PRESCRIBED KINEMATIC')
        self.assertEqual(final['phase2_force_balance_role'], 'DIAGNOSTIC ONLY')
        self.assertEqual(final['net_up_n'], '')
        for key, expected in (('height_agl_m', 20.25), ('forward_distance_m', 6.25),
                              ('lateral_distance_m', .75), ('left_nacelle_deg', 35), ('right_nacelle_deg', 45)):
            self.assertAlmostEqual(float(final[key]), expected)

    def test_cli_skip_keeps_existing_reports_and_explains_strict_block(self):
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as directory:
            audit = Path(directory) / 'audit.csv'
            flags = ['--rotor-model', 'unsupported', '--duration', '1', '--transition-duration', '.2',
                     '--transition-strict', '--transition-start-height-m', '20',
                     '--transition-start-velocity', '12:0:0', '--transition-pitch-deg', '0',
                     '--transition-body-velocity-mode', 'skip', '--transition-audit', str(audit)]
            with patch('builtins.input', side_effect=[''] * 5) as prompts, contextlib.redirect_stdout(output):
                tmpe.main(flags)
            with audit.open(newline='') as stream:
                row, = csv.DictReader(stream)
            report_files = {file.name for file in Path(directory).rglob('*.csv')}
        self.assertEqual(prompts.call_count, 5)
        self.assertEqual(report_files, {'audit.csv', 'stage2_checkpoints.csv', 'stage2_blockers.csv',
                                        'stage2_rotors.csv', 'stage2_aero.csv'})
        self.assertEqual(row['body_velocity_mode'], 'SKIP')
        self.assertEqual(row['body_velocity_mode_source'], '--transition-body-velocity-mode')
        for axis in 'uvw':
            self.assertEqual(row[f'body_{axis}_mps'], '')
        summary, _ = output.getvalue().split('PHASE 1 — HELICOPTER TAKEOFF', 1)
        self.assertIn('SKIP', summary)
        self.assertIn('Force-based advancement is blocked', output.getvalue())
        self.assertIn('CG airspeed uses the ground-velocity and wind vectors directly.', output.getvalue())
        self.assertRegex(output.getvalue(), r'Combined tip Mach estimate +0\.662764 +0\.662764')

    def test_cli_fixed_test_pitch_records_selection_and_rejects_invalid_inputs(self):
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as directory:
            audit = Path(directory) / 'audit.csv'
            flags = ['--rotor-model', 'unsupported', '--duration', '1', '--transition-duration', '.2',
                     '--transition-kinematic', '12:0:0', '--transition-start-height-m', '20',
                     '--transition-pitch-mode', 'fixed-test', '--transition-fixed-test-pitch-deg', '-2',
                     '--transition-audit', str(audit)]
            with patch('builtins.input', side_effect=[''] * 5) as prompts, contextlib.redirect_stdout(output):
                tmpe.main(flags)
            self.assertEqual(prompts.call_count, 5)
            with audit.open(newline='') as stream:
                rows = list(csv.DictReader(stream))
            with (Path(directory) / 'audit_reports' / 'stage2_checkpoints.csv').open(newline='') as stream:
                checkpoint = next(csv.DictReader(stream))
        self.assertEqual({row['pitch_mode'] for row in rows}, {'FIXED TEST VALUE'})
        self.assertEqual({float(row['pitch_attitude_deg']) for row in rows}, {-2})
        self.assertEqual(checkpoint['pitch_mode'], 'FIXED TEST VALUE')
        summary, _ = output.getvalue().split('PHASE 1 — HELICOPTER TAKEOFF', 1)
        self.assertIn('FIXED TEST VALUE', summary)

        for flags in (['--transition-pitch-mode', 'fixed-test'],
                      ['--transition-pitch-mode', 'fixed-test', '--transition-fixed-test-pitch-deg', 'nan'],
                      ['--transition-pitch-mode', 'off', '--transition-pitch-deg', '3']):
            with (self.subTest(flags=flags), patch('builtins.input') as prompts,
                  contextlib.redirect_stderr(io.StringIO()), self.assertRaises(SystemExit)):
                tmpe.main(flags)
            prompts.assert_not_called()

    def test_cli_prescribed_body_rates_convert_degrees_and_are_audited_at_each_step(self):
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as directory:
            audit = Path(directory) / 'audit.csv'
            flags = ['--rotor-model', 'prototype-fixed-ct', '--duration', '1', '--transition-duration', '.2',
                     '--transition-force-demo', '--transition-aero', 'constants', '--transition-start-height-m', '20',
                     '--transition-start-velocity', '12:0:0', '--transition-pitch-deg', '0',
                     '--transition-body-rate-mode', 'prescribed', '--transition-body-rates-deg-s', '6:-3:9',
                     '--transition-demo-hub-offsets-m', '2:-3:-1:3:4:-2',
                     '--transition-audit', str(audit)]
            with patch('builtins.input', side_effect=[''] * 5), contextlib.redirect_stdout(output):
                tmpe.main(flags)
            with audit.open(newline='') as stream:
                rows = list(csv.DictReader(stream))
            report_files = {file.name for file in Path(directory).rglob('*.csv')}
        self.assertEqual(report_files, {'audit.csv', 'stage2_checkpoints.csv', 'stage2_blockers.csv',
                                        'stage2_rotors.csv', 'stage2_aero.csv'})
        self.assertEqual([float(row['phase2_time_s']) for row in rows], [0, .1, .2])
        for row in rows:
            self.assertEqual(row['body_rates_status'], 'USER-PRESCRIBED')
            for axis, value in zip('pqr', (6, -3, 9)):
                self.assertAlmostEqual(float(row[f'body_{axis}_rad_s']), math.radians(value))
            for side in ('left', 'right'):
                self.assertIn('UNVERIFIED', row[f'{side}_cg_to_hub_status'])
                self.assertTrue(row[f'{side}_hub_u_body_mps'])
                self.assertTrue(row[f'{side}_hub_u_mast_mps'])
        self.assertIn('USER-PRESCRIBED', output.getvalue())

    def test_legacy_demo_flags_bypass_phase2_prompt(self):
        for flag in ('--illustrative-transition', '--illustrative-rotor-flow'):
            with self.subTest(flag=flag), tempfile.TemporaryDirectory() as directory:
                audit = Path(directory) / 'audit.csv'
                flags = ['--rotor-model', 'prototype-fixed-ct', '--duration', '1', '--transition-duration', '.1',
                         '--transition-pitch-deg', '0', '--transition-audit', str(audit), flag]
                with patch('builtins.input', side_effect=[''] * 5) as prompts, contextlib.redirect_stdout(io.StringIO()):
                    tmpe.main(flags)
                with audit.open(newline='') as stream:
                    first = next(csv.DictReader(stream))
                self.assertEqual(prompts.call_count, 5)
                self.assertEqual(first['phase2_mode_source'], flag)
                self.assertEqual(first['phase2_requested_mode'], 'ILLUSTRATIVE PLANAR FORCE DEMONSTRATION')
                if flag == '--illustrative-rotor-flow':
                    for side in ('left', 'right'):
                        for axis in ('h', 'y'):
                            self.assertEqual(float(first[f'{side}_rotor_{axis}_n']), 0)
                            self.assertEqual(first[f'{side}_rotor_{axis}_status'], 'ASSUMED')

    def test_cli_nasa_demo_records_each_coefficient_source_per_evaluation(self):
        common = ['--transition-force-demo', '--rotor-model', 'prototype-fixed-ct', '--prototype-ct', '.012',
                  '--duration', '1', '--conversion-duration', '2', '--transition-duration', '.2',
                  '--transition-start-height-m', '20', '--transition-start-velocity', '25:0:0',
                  '--transition-end', '45:45', '--transition-pitch-deg', '5']
        cases = (
            ([], 'nasa', 'unavailable'),
            (['--transition-aero', 'nasa', '--illustrative-rotor-flow'], 'nasa', 'interpolated'),
            (['--transition-aero', 'constants'], 'constants', 'illustrative constant'),
        )
        for flags, model, expected in cases:
            with self.subTest(flags=flags), tempfile.TemporaryDirectory() as directory:
                audit = Path(directory) / 'audit.csv'
                output = io.StringIO()
                with patch('builtins.input', side_effect=[''] * 5), contextlib.redirect_stdout(output):
                    tmpe.main([*common, *flags, '--transition-audit', str(audit)])
                with (audit.parent / 'audit_reports' / 'stage2_aero.csv').open(newline='') as stream:
                    rows = list(csv.DictReader(stream))
            report = output.getvalue().split('WING/AERO STATUS', 1)[1]
            self.assertEqual({row['aero_selected_model'] for row in rows}, {model})
            self.assertEqual({row['cl_lookup_kind'] for row in rows}, {expected})
            self.assertEqual({row['cd_lookup_kind'] for row in rows}, {expected})
            self.assertEqual(report.count('Phase 2 t = '), len(rows))
            if expected == 'unavailable':
                self.assertEqual(len(rows), 1)
                self.assertEqual((rows[0]['cl'], rows[0]['cd']), ('', ''))
                self.assertEqual(rows[0]['wing_pylon_lookup_query'], 'NOT QUERIED')
                self.assertIn('CL/CD lookup — NOT QUERIED', report)
                self.assertTrue(rows[0]['cl_lookup_reason'])
            elif expected == 'interpolated':
                self.assertGreater(len(rows), 1)
                self.assertTrue(all(row['wing_pylon_lookup_query'] == 'QUERIED' for row in rows))
                self.assertIn('CL/CD lookup — QUERIED', report)
                self.assertIn('Table 4-II', rows[0]['cl_lookup_source'])
                self.assertIn('Table 4-IV', rows[0]['cd_lookup_source'])
                self.assertIn('xv15_wing_pylon_cl_lookup.csv', report)
                self.assertIn(rows[0]['cd_lookup_rows'], report)
                self.assertIn('NASA table interpolation', report)
            else:
                self.assertEqual({(float(row['cl']), float(row['cd'])) for row in rows}, {(.5, .08)})
                self.assertIn('illustrative software-test constants', report)

    def test_cli_missing_nasa_drag_file_keeps_lift_lookup_and_explains_drag_gap(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            data = root / 'data(v.2)'
            missing = 'xv15_wing_pylon_cd_lookup.csv'
            shutil.copytree(tmpe.DATA_DIR, data, ignore=shutil.ignore_patterns(missing))
            audit = root / 'audit.csv'
            flags = ['--transition-force-demo', '--illustrative-rotor-flow', '--rotor-model', 'prototype-fixed-ct',
                     '--prototype-ct', '.012', '--duration', '1', '--conversion-duration', '2',
                     '--transition-duration', '.2', '--transition-start-height-m', '20',
                     '--transition-start-velocity', '25:0:0', '--transition-end', '45:45',
                     '--transition-pitch-deg', '5', '--transition-audit', str(audit)]
            output = io.StringIO()
            with (patch.object(tmpe, 'DATA_DIR', data), patch('builtins.input', side_effect=[''] * 5),
                  contextlib.redirect_stdout(output)):
                tmpe.main(flags)
            with audit.open(newline='') as stream:
                row, = csv.DictReader(stream)
        self.assertEqual(row['aero_selected_model'], 'nasa')
        self.assertEqual(row['cl_lookup_kind'], 'interpolated')
        self.assertGreater(float(row['cl']), 1)
        self.assertEqual(row['cd'], '')
        self.assertEqual(row['cd_lookup_kind'], 'unavailable')
        self.assertIn(f'Missing lookup file {data / missing}', row['cd_lookup_reason'])
        self.assertIn(f'Missing lookup file {data / missing}', output.getvalue())

    def test_force_demo_stops_at_independent_start_when_thrust_is_unavailable(self):
        aircraft, environment = tmpe.Aircraft(), tmpe.Environment()
        takeoff = tmpe.simulate_takeoff(aircraft, environment, 1, .1, rotor_model='unsupported')
        result = tmpe.simulate_transition(
            takeoff, aircraft, environment, None, 1, .1, (0, 0), force_demonstration=True,
            prescribed_start_height_m=20, initial_velocity_mps=(20, 0, 1),
        )
        row, = result['rows']
        self.assertEqual(result['elapsed_s'], 0)
        self.assertEqual(result['final_state'].height_agl_m, 20)
        self.assertEqual(row['phase2_start_acceptance_status'], 'ACCEPTED')
        self.assertIn('left rotor thrust', result['reason'].lower())
        self.assertIn('right rotor thrust', result['reason'].lower())
        for key in ('left_thrust_n', 'right_thrust_n', 'net_forward_n', 'net_up_n'):
            self.assertIsNone(row[key])

    def test_default_conversion_completes_with_blocked_forward_flight(self):
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as directory:
            audit = Path(directory) / 'audit.csv'
            with patch('builtins.input', side_effect=[''] * 5 + ['5', '']) as prompts:
                with contextlib.redirect_stdout(output):
                    tmpe.main(['--verbose', '--rotor-model', 'prototype-fixed-ct', '--prototype-ct', '.009',
                               '--transition-strict', '--transition-audit', str(audit)])
            with audit.open(newline='') as stream:
                preflight, = csv.DictReader(stream)
            with (Path(directory) / 'audit_reports' / 'stage2_checkpoints.csv').open(newline='') as stream:
                checkpoint, = csv.DictReader(stream)
        report = output.getvalue()
        self.assertEqual(prompts.call_count, 7)
        self.assertIn('Phase 2 forward-flight duration (s)', prompts.call_args_list[-1].args[0])
        self.assertIn('NACELLE CONVERSION — PRESCRIBED SCHEDULE', report)
        self.assertIn('Conversion elapsed — 12 / 12 s (COMPLETED)', report)
        self.assertRegex(report, r'(?m)^ *0 +90 +90$')
        self.assertRegex(report, r'(?m)^ *12 +0 +0$')
        self.assertIn('Forward-flight elapsed — 0 / 10 s', report)
        self.assertIn('FINAL STATE — PHASE 1 (RETAINED STATE)', report)
        self.assertNotIn('FINAL STATE — PHASE 2', report)
        self.assertIn('TAKEOFF STATUS         : GROUNDED', report)
        self.assertNotIn('ILLUSTRATIVE time history', report)
        self.assertEqual(preflight['conversion_status'], 'COMPLETED')
        self.assertEqual(float(preflight['conversion_duration_s']), 12)
        self.assertEqual(float(preflight['conversion_elapsed_s']), 12)
        self.assertEqual(preflight['phase2_time_s'], '')
        self.assertEqual(float(preflight['simulation_time_s']), 17)
        self.assertEqual(preflight['phase2_start_acceptance_status'], 'REJECTED')
        self.assertIn('position and velocity', preflight['conversion_state_assumption'])
        self.assertEqual(checkpoint['conversion_status'], 'COMPLETED')
        self.assertEqual(float(checkpoint['phase2_requested_duration_s']), 10)
        self.assertEqual(float(preflight['phase2_requested_duration_s']), 10)


if __name__ == '__main__':
    unittest.main()

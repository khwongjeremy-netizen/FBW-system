import contextlib
from importlib.util import find_spec
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from test_tmpe import tmpe


class AnimationTraceTests(unittest.TestCase):
    def setUp(self):
        self.aircraft = tmpe.Aircraft()
        self.environment = tmpe.Environment(windspeed=5, winddirection=275)

    def test_takeoff_capture_preserves_force_evaluations_and_actual_states(self):
        def takeoff(capture):
            evaluations = []

            def forces(time, height, velocity):
                evaluations.append((time, height, velocity))
                return dict(left_proprotor_thrust_n=35000 + 1000 * time,
                            right_proprotor_thrust_n=36000, other_vertical_force_n=0)

            result = tmpe.simulate_takeoff(self.aircraft, self.environment, .35, .12,
                                           force_provider=forces, capture_animation=capture)
            return result, evaluations

        original, original_evaluations = takeoff(False)
        captured, captured_evaluations = takeoff(True)
        frames = captured.pop('animation_frames')
        self.assertEqual(original, captured)
        self.assertEqual(original_evaluations, captured_evaluations)
        self.assertEqual(len(frames), 4)
        self.assertEqual(frames[0]['simulation_time_s'], 0)
        self.assertEqual(frames[0]['height_agl_m'], 0)
        self.assertEqual(frames[0]['vertical_velocity_mps'], 0)
        for frame, (time, height, velocity) in zip(frames[:-1], original_evaluations, strict=True):
            with self.subTest(time=time):
                self.assertEqual(frame['simulation_time_s'], time)
                self.assertEqual(frame['height_agl_m'], height)
                self.assertEqual(frame['vertical_velocity_mps'], velocity)
                self.assertEqual(frame['left']['value'], 35000 + 1000 * time)
                self.assertEqual(frame['right']['value'], 36000)
        for frame, state in zip(frames[1:], original['history'], strict=True):
            self.assertEqual(frame['simulation_time_s'], state['time_s'])
            self.assertEqual(frame['height_agl_m'], state['height_agl_m'])
            self.assertEqual(frame['vertical_velocity_mps'], state['vertical_velocity_mps'])

    def test_staged_trace_preserves_modes_and_full_resolution(self):
        takeoff = tmpe.simulate_takeoff(self.aircraft, self.environment, .35, .12,
                                        rotor_model='prototype-fixed-ct', capture_animation=True)
        configurations = (
            {'force_demonstration': True, 'initial_velocity_mps': (12, 0, 0)},
            {'force_demonstration': False, 'prescribed_velocity_mps': (12, 2, 1),
             'roll_attitude_deg': 2},
        )
        for expected_status, options in zip(('CALCULATED', 'PRESCRIBED'), configurations, strict=True):
            with self.subTest(expected_status=expected_status):
                scenario = dict(conversion_duration_s=.31, prescribed_start_height_m=20,
                                pitch_attitude_deg=5, heading_deg=45, **options)
                original = tmpe.simulate_transition(takeoff, self.aircraft, self.environment, None,
                                                    .27, .12, (70, 50), **scenario)
                captured = tmpe.simulate_transition(takeoff, self.aircraft, self.environment, None,
                                                    .27, .12, (70, 50), capture_animation=True, **scenario)
                trace = tmpe.build_animation_trace(self.environment, takeoff, captured,
                                                   phase1_duration=.35, phase2_duration=.27)
                captured.pop('animation_wing_force_basis')
                captured['conversion'].pop('animation_frames')
                self.assertEqual(original, captured)
                self.assertEqual(original['status'], expected_status)
                self.assertEqual(trace['wind_from_deg'], 275)
                self.assertEqual(trace['wind_velocity_ned_mps'], tmpe.wind_velocity_ned(5, 275))

                conversion_frames = [frame for frame in trace['frames'] if frame['phase'] == 'Conversion']
                self.assertEqual(len(conversion_frames), 4)
                for frame, time in zip(conversion_frames, (0, .12, .24, .31), strict=True):
                    self.assertAlmostEqual(frame['simulation_time_s'], .35 + time)
                    self.assertAlmostEqual(frame['left_nacelle_deg'], 90 + (70 - 90) * time / .31)
                    self.assertAlmostEqual(frame['right_nacelle_deg'], 90 + (50 - 90) * time / .31)
                    self.assertEqual(frame['height_agl_m'], takeoff['motion']['height_agl_m'])
                    self.assertEqual(frame['vertical_velocity_mps'], takeoff['motion']['vertical_velocity_mps'])

                flight_frames = [frame for frame in trace['frames'] if frame['phase'] == 'Phase 2']
                self.assertEqual([frame['phase2_time_s'] for frame in flight_frames], [0, .12, .24, .27])
                for frame, row in zip(flight_frames, original['rows'], strict=True):
                    for field in ('simulation_time_s', 'height_agl_m', 'forward_distance_m',
                                  'lateral_distance_m', 'forward_velocity_mps', 'lateral_velocity_mps',
                                  'vertical_velocity_mps', 'pitch_attitude_deg', 'roll_attitude_deg',
                                  'heading_deg', 'left_nacelle_deg', 'right_nacelle_deg', 'trajectory_status',
                                  'lift_n', 'drag_n', 'left_rotor_h_n', 'right_rotor_y_n'):
                        self.assertEqual(frame.get(field), row.get(field), field)

    def test_blocked_run_has_ground_state_and_preflight_reason(self):
        takeoff = tmpe.simulate_takeoff(self.aircraft, self.environment, 0, .1, capture_animation=True)
        transition = tmpe.simulate_transition(takeoff, self.aircraft, self.environment, None, 1, .1,
                                             (0, 30), force_demonstration=False, conversion_duration_s=.25,
                                             capture_animation=True)
        trace = tmpe.build_animation_trace(self.environment, takeoff, transition,
                                           phase1_duration=0, phase2_duration=1)
        first, *_, final = trace['frames']
        self.assertEqual(first['phase'], 'Phase 1')
        self.assertEqual(first['simulation_time_s'], 0)
        self.assertEqual(first['height_agl_m'], 0)
        self.assertIsNone(first['left']['value'])
        self.assertEqual(final['phase'], 'Phase 2')
        self.assertEqual(final['height_agl_m'], 0)
        self.assertEqual(final['audit_record'], 'PREFLIGHT ONLY')
        self.assertEqual(final['first_force_blocker'], transition['first_blocker'])
        self.assertFalse(transition['rows'])

    def test_zero_duration_phases_keep_one_state_each(self):
        takeoff = tmpe.simulate_takeoff(self.aircraft, self.environment, 0, .1, capture_animation=True)
        transition = tmpe.simulate_transition(takeoff, self.aircraft, self.environment, None, 0, .1,
                                             (0, 30), prescribed_velocity_mps=(20, 2, 1),
                                             prescribed_start_height_m=4, conversion_duration_s=0,
                                             capture_animation=True)
        trace = tmpe.build_animation_trace(self.environment, takeoff, transition,
                                           phase1_duration=0, phase2_duration=0)
        first, conversion, forward_flight = trace['frames']
        self.assertEqual([frame['phase'] for frame in trace['frames']], ['Phase 1', 'Conversion', 'Phase 2'])
        self.assertEqual([frame['simulation_time_s'] for frame in trace['frames']], [0, 0, 0])
        self.assertEqual(first['height_agl_m'], conversion['height_agl_m'])
        self.assertEqual((conversion['left_nacelle_deg'], conversion['right_nacelle_deg']), (0, 30))
        self.assertEqual(forward_flight['height_agl_m'], 4)
        self.assertEqual(forward_flight['forward_distance_m'], 0)
        self.assertEqual(forward_flight['lateral_distance_m'], 0)


class AnimationForceReadoutTests(unittest.TestCase):
    def test_in_plane_readouts_distinguish_zero_from_missing_per_rotor(self):
        with patch.object(sys, 'path', [str(tmpe.PROJECT_DIR), *sys.path]):
            from tmpe_animation_forces import _rotor_in_plane

        frame = dict(phase='Phase 2', left_rotor_h_n=0, left_rotor_h_status='ASSUMED',
                     right_rotor_h_n=None, right_rotor_h_reason='C₁R/L unavailable',
                     left_rotor_y_n=60, left_rotor_y_status='CALCULATED',
                     right_rotor_y_n=-20, right_rotor_y_status='CALCULATED')
        left_h = _rotor_in_plane(frame, 'left', 'h')
        right_h = _rotor_in_plane(frame, 'right', 'h')
        self.assertEqual((left_h.value_n, left_h.status), (0, 'assumed'))
        self.assertEqual((right_h.value_n, right_h.direction, right_h.status), (None, None, 'unavailable'))
        self.assertEqual(right_h.reason, 'C₁R/L unavailable')
        self.assertEqual(_rotor_in_plane(frame, 'left', 'y').value_n, 60)
        self.assertEqual(_rotor_in_plane(frame, 'right', 'y').value_n, -20)


class AnimationTimelineTests(unittest.TestCase):
    def test_headless_export_without_gif_libraries_saves_a_standalone_player(self):
        with patch.object(sys, 'path', [str(tmpe.PROJECT_DIR), *sys.path]):
            import tmpe_animation

        trace = dict(frames=[dict(phase='Phase 1', simulation_time_s=0)])
        output = io.StringIO()
        with tempfile.TemporaryDirectory() as directory:
            expected = Path(directory).resolve() / 'tmpe-flight.html'
            with (patch.object(tmpe_animation, 'DEFAULT_EXPORT_PATH', expected.with_suffix('.gif')),
                  patch.object(tmpe_animation, 'display_animation', return_value=False),
                  patch.object(tmpe_animation, 'export_gif', side_effect=ImportError),
                  contextlib.redirect_stdout(output)):
                self.assertEqual(tmpe_animation.show_animation(trace), expected)
            self.assertIn('"phase":"Phase 1"', expected.read_text(encoding='utf-8'))
        self.assertIn(f'Animation saved — {expected}', output.getvalue())

    def test_playback_preserves_phase_boundaries_and_zero_duration(self):
        with patch.object(sys, 'path', [str(tmpe.PROJECT_DIR), *sys.path]):
            from tmpe_animation import PlaybackTimeline

        for duration, conversion_samples in ((0, (0,)), (.3, (0, .1, .2, .3))):
            with self.subTest(conversion_duration=duration):
                frames = [dict(phase='Phase 1', simulation_time_s=0)]
                frames.extend(dict(phase='Conversion', simulation_time_s=time) for time in conversion_samples)
                frames.append(dict(phase='Phase 2', simulation_time_s=duration))
                timeline = PlaybackTimeline(frames)
                self.assertEqual(timeline.index_at(0), 0)
                self.assertEqual(timeline.index_at(timeline.duration), len(frames) - 1)
                for index, offset in enumerate(timeline.offsets):
                    self.assertEqual(timeline.index_at(offset), index)
                    if index:
                        self.assertGreater(offset, timeline.offsets[index - 1])
                        self.assertEqual(timeline.index_at(offset - 1e-6), index - 1)

    def test_html_embeds_custom_state_timing_wind_and_blocker(self):
        with patch.object(sys, 'path', [str(tmpe.PROJECT_DIR), *sys.path]):
            from tmpe_animation import export_html

        state = dict(north_distance_m=25, east_distance_m=11, height_agl_m=8,
                     altitude_msl_m=258, ground_elevation_msl_m=250,
                     north_velocity_mps=-2, east_velocity_mps=4, vertical_velocity_mps=.5,
                     pitch_attitude_deg=7, roll_attitude_deg=-5, heading_deg=100,
                     left_nacelle_deg=87, right_nacelle_deg=85)
        trace = dict(frames=(
            dict(state, phase='Phase 1', simulation_time_s=0),
            dict(state, phase='Conversion', simulation_time_s=.3),
            dict(state, phase='Phase 2', simulation_time_s=.52, phase2_requested_mode='STRICT PHYSICS',
                 audit_record='PREFLIGHT ONLY', first_force_blocker='NASA coefficients unavailable'),
        ), wind_speed_mps=4, wind_from_deg=90, wind_velocity_ned_mps=(0, -4, 0),
            phase_durations={'Phase 1': .3, 'Conversion': .22, 'Phase 2': .5},
            phase_elapsed={'Phase 1': .3, 'Conversion': .22, 'Phase 2': 0}, transition_status='UNAVAILABLE')

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'scenario.html'
            player = export_html(trace, path).read_text(encoding='utf-8')
        start = '<script type="application/json" id="flight-data">'
        data = json.loads(player.split(start)[1].split('</script>')[0])
        final = data['frames'][-1]
        self.assertEqual(data['wind'], {'speed': 4, 'bearing': 90, 'velocity': [0, -4, 0]})
        self.assertEqual(list(data['phaseTiming'].values()), ['0.3 s', '0.22 s', '0 of 0.5 s'])
        self.assertEqual(final['time'], .52)
        self.assertEqual(final['position'], [25, 11, 8])
        self.assertEqual(final['velocity'], [-2, 4, .5])
        self.assertEqual((final['altitudeMSL'], final['groundElevationMSL']), (258, 250))
        self.assertEqual(final['attitude'], [7, -5, 100])
        self.assertEqual(final['nacelles'], [87, 85])
        self.assertEqual(final['trajectory'], 'unavailable')
        self.assertEqual(final['detail'], 'NASA coefficients unavailable')
        self.assertFalse(any(force['direction'] for force in final['forces']))


@unittest.skipUnless(find_spec('matplotlib'), 'Matplotlib is required for PNG plots')
class HistoryPlotTests(unittest.TestCase):
    def test_history_uses_exact_samples_and_leaves_unavailable_loads_blank(self):
        with patch.object(sys, 'path', [str(tmpe.PROJECT_DIR), *sys.path]):
            from tmpe_plots import history_figure

        frames = (
            dict(phase='Phase 1', simulation_time_s=0, height_agl_m=15, north_distance_m=50, east_distance_m=33),
            dict(phase='Phase 1', simulation_time_s=.27, height_agl_m=17, north_distance_m=51, east_distance_m=34),
            dict(phase='Conversion', simulation_time_s=.27, left_nacelle_deg=90, right_nacelle_deg=70),
            dict(phase='Conversion', simulation_time_s=.52, left_nacelle_deg=40, right_nacelle_deg=10),
            dict(phase='Phase 2', simulation_time_s=.52, lift_n=None, drag_n=None),
        )
        figure = history_figure(trace=dict(frames=frames, transition_status='UNAVAILABLE'))
        height, position = figure.axes[:2]
        self.assertEqual(list(height.lines[0].get_xdata()), [0, .27])
        self.assertEqual(list(height.lines[0].get_ydata()), [15, 17])
        self.assertEqual([list(line.get_ydata()) for line in position.lines], [[50, 51], [33, 34]])
        nacelles, lift, drag = figure.axes[4:7]
        self.assertEqual([list(line.get_ydata()) for line in nacelles.lines], [[90, 40], [70, 10]])
        self.assertFalse(lift.lines)
        self.assertFalse(drag.lines)

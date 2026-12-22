"""Terminal review, provenance, and shared scenario validation."""

import contextlib
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from test_tmpe import tmpe


class ScenarioInterfaceTests(unittest.TestCase):
    def setUp(self):
        self.settings = tmpe.scenario_inputs(tmpe.Aircraft())
        self.parsers = {setting.key: setting.parse for setting in self.settings}
        self.preview = Mock()

    def review(self, overrides=None, *, answer=None, mode='custom', interactive=False):
        args = SimpleNamespace(animate=False, non_interactive=not interactive, **(overrides or {}))
        with patch('builtins.input', side_effect=answer), contextlib.redirect_stdout(io.StringIO()):
            return tmpe.reviewed_scenario(self.settings, args, self.preview, mode=mode)

    def test_mode_menu_defaults_retries_and_cancels(self):
        for entered, expected in ((['bad', ''], 'custom'), (['2'], 'experimental'), (['3'], None)):
            with (self.subTest(entered=entered), patch('builtins.input', side_effect=entered),
                  contextlib.redirect_stdout(io.StringIO()) as output):
                self.assertEqual(tmpe.select_simulation_mode(), expected)
                self.assertIn('Custom Flight Simulation', output.getvalue())
                self.assertIn('Custom Experimental Validation', output.getvalue())
                self.assertNotIn('NASA trim benchmark', output.getvalue())
                self.assertNotIn('Preprogrammed mathematical test', output.getvalue())
        with patch('builtins.input', side_effect=EOFError), contextlib.redirect_stdout(io.StringIO()):
            self.assertIsNone(tmpe.select_simulation_mode())

    def test_basic_inputs_retry_then_keep_other_components_and_their_sources(self):
        wind_answers = iter(['-1', 'nan', '3'])
        answers = {'Ground elevation MSL': '115', 'Initial height AGL': 'default',
                   'Initial heading': '270', 'Integration timestep': '.05'}

        def answer(prompt):
            if prompt.startswith('Wind speed'):
                return next(wind_answers)
            return next((value for label, value in answers.items() if prompt.startswith(label)), '')

        values, _, records, animate, durations = self.review(
            {'start_position': (14, 21, 32), 'start_attitude': (2, 3, 40)}, answer=answer, interactive=True)
        self.assertFalse(animate)
        self.assertEqual(values['wind_speed'], 3)
        self.assertEqual(values['ground_elevation'], 115)
        self.assertEqual(values['start_position'], (14, 21, 0))
        self.assertEqual(values['start_attitude'], (2, 3, 270))
        self.assertEqual(values['dt'], .05)
        self.assertEqual(durations, (10, 12, 20))
        records = {row['parameter']: row for row in records}
        for parameter, source in (('Initial north position', '--start-position'),
                                  ('Initial height AGL', 'TMPE scenario default'),
                                  ('Initial roll', '--start-attitude'),
                                  ('Initial heading', 'Interactive scenario review')):
            self.assertEqual(records[parameter]['source'], source)
            self.assertEqual(records[parameter]['applicable_phase'], 'Phase 1')
        self.assertEqual(records['Initial altitude MSL']['value'], 115)
        self.assertEqual(records['Initial heading']['default_value'], 0)
        self.assertEqual(records['Initial heading']['validation_status'], 'VALID')

    def test_edit_restore_and_cancel_preserve_preset_defaults(self):
        decisions = iter(['2', '3', ''])
        winds = iter(['6', '9'])

        def answer(prompt):
            if prompt.startswith('Scenario action'):
                return next(decisions)
            if prompt.startswith('Wind speed'):
                return next(winds)
            return ''

        values, supplied, _, _, _ = self.review({'air_density': 1.1}, answer=answer, interactive=True)
        self.assertEqual((values['air_density'], values['wind_speed']), (1.225, 0))
        self.assertEqual(supplied, {})
        previews = [{row['parameter']: row['value'] for row in call.args[0]} for call in self.preview.call_args_list]
        self.assertEqual([preview['Wind speed'] for preview in previews], [6, 9, 0])

        def cancel(prompt):
            return '4' if prompt.startswith('Scenario action') else ''

        self.assertIsNone(self.review(answer=cancel, interactive=True))
        values, supplied, _, _, _ = self.review(mode='test')
        self.assertEqual((values['air_density'], values['wind_speed']), (1.225, 0))
        self.assertEqual(supplied, {})
        with self.assertRaisesRegex(ValueError, 'preprogrammed mathematical test'):
            self.review({'wind_speed': 4}, mode='test')

    def test_interactive_advanced_mode_uses_supported_options(self):
        prompts = []
        answers = {'Customize advanced': 'yes', 'Physics mode': 'strict',
                   'Initial east position': '5', 'Initial east ground velocity': '4',
                   'Phase 2 diagnostic pitch method': 'nasa-trim'}

        def answer(prompt):
            prompts.append(prompt)
            return next((value for label, value in answers.items() if prompt.startswith(label)), '')

        values, _, records, _, _ = self.review(answer=answer, interactive=True)
        self.assertEqual(values['physics_mode'], 'strict')
        self.assertEqual(values['pitch_mode'], 'nasa-trim')
        self.assertEqual(values['start_position'], (0, 5, 0))
        self.assertEqual(values['start_velocity'], (0, 4, 0))
        self.assertFalse(any(prompt.startswith('Rotor baseline model') for prompt in prompts))
        records = {row['parameter']: row for row in records}
        self.assertEqual(records['Rotor baseline model']['status'], 'UNAVAILABLE')
        self.assertEqual(records['Strict trajectory support']['validation_status'], 'UNAVAILABLE')

    def test_shared_parsers_reject_invalid_nonfinite_and_out_of_range_values(self):
        invalid = {
            'wind_speed': ('', 'word', '-1', 'nan', 'inf'), 'wind_from': ('-1', '361'),
            'air_density': ('-1', '0', 'nan', 'inf'), 'temperature': ('-273.15', 'inf'),
            'start_position': ('0:0:-1', '0:0:nan'), 'start_attitude': ('0:90:0', '0:0:361'),
            'nacelle_start': ('91', '-1'), 'nacelle_end': ('nan',), 'phase1_duration': ('0', '-1', '1e308'),
            'conversion_duration': ('nan',), 'dt': ('0', '-.01', '.009', '.101'),
            'transition_flaps': ('20:40',), 'physics_mode': ('unknown',),
        }
        for key, entries in invalid.items():
            for entry in entries:
                with self.subTest(key=key, entry=entry), self.assertRaises(ValueError):
                    self.parsers[key](entry)
        self.assertEqual(self.parsers['wind_from']('360'), 360)
        self.assertEqual(self.parsers['start_attitude']('1:2:270'), (1, 2, 270))
        self.assertEqual(self.parsers['ground_elevation']('-30'), -30)

    def test_mode_conflicts_and_missing_input_are_distinct(self):
        configurations = (
            ({'pitch_mode': 'nasa-trim'}, 'requires strict'),
            ({'physics_mode': 'strict', 'pitch_mode': 'nasa-trim', 'start_attitude': (0, 3, 0)}, 'default initial pitch'),
            ({'physics_mode': 'strict', 'rotor_ct': .011}, 'require illustrative'),
            ({'collective_pitch': 8}, 'require the collective'),
            ({'rotor_model': 'collective'}, 'requires blade collective pitch'),
            ({'rotor_model': 'collective', 'collective_pitch': 8}, 'UNCALIBRATED'),
            ({'conversion_duration': 1e-20}, 'distinguishable'),
        )
        for overrides, message in configurations:
            with self.subTest(overrides=overrides), self.assertRaisesRegex(ValueError, message):
                self.review(overrides)

    def test_validated_external_inputs_keep_source_provenance(self):
        with tempfile.TemporaryDirectory() as directory:
            polar = Path(directory) / 'polar.csv'
            polar.write_text('alpha_deg,cl,cd\n0,0,.04\n5,.7,.05\n', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, 'requires strict'):
                self.review({'aero_polar': polar})
            with self.assertRaisesRegex(ValueError, 'replaces the flap-indexed'):
                self.review({'aero_polar': polar, 'physics_mode': 'strict', 'transition_flaps': (0, 0)})
            _, _, records, _, _ = self.review({'aero_polar': polar, 'physics_mode': 'strict'})
            record = next(row for row in records if row['parameter'] == 'External aerodynamic polar CSV path')
            self.assertEqual((record['value'], record['source'], record['applicable_phase']),
                             (polar, '--aero-polar', 'Phase 2'))

        fixture = Path(__file__).parent / 'fixtures' / 'collective_illustrative.json'
        overrides = {'rotor_model': 'collective', 'collective_pitch': 8, 'collective_config': fixture}
        values, _, _, _, _ = self.review(overrides)
        self.assertEqual(values['collective_pitch'], 8)
        with self.assertRaisesRegex(ValueError, 'outside provisional-software bounds'):
            self.review(dict(overrides, collective_pitch=150))


if __name__ == '__main__':
    unittest.main()

"""Check custom validation and the isolated XV-15 regression."""

from contextlib import redirect_stdout
import csv
import importlib.util
from io import StringIO
import json
import math
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

from test_tmpe import tmpe


ENGINE = Path(tmpe.__file__)
EXPERIMENTAL = runpy.run_path(str(ENGINE.with_name('tmpe_experimental_validation.py')))
EVALUATE = EXPERIMENTAL['evaluate_xv15_experimental']
SUMMARIZE = EXPERIMENTAL['summarize_xv15_experimental']
CALCULATE = tmpe.calculate_xv15_isolated_hover
MEASUREMENT = dict(run=15, point=10, tip_speed_fps=768.4, tip_mach=.6900,
                   collective_deg_reported=6., ct_measured=.009207, cp_measured=.000796)
OPERATING_POINT = dict(ct=.009208, tip_mach=.6901, source_page=16)
HOVER_CONDITION = dict(model='isolated_hover', rotor_rpm=589., thrust_coefficient=.01,
                       temperature_c=15., air_density_kg_m3=1.225)
TRIM_CONDITION = dict(model='aircraft_trim', true_airspeed_mps=50.,
                      static_pressure_pa=80000., temperature_c=15.)
SINGLE_ROTOR = 'single_rotor_shaft'


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def validation_condition(test_id, values):
    return dict(test_id=test_id, values=values, sources=dict.fromkeys(values, 'Test operating inputs'))


def power_reference(test_id, shaft_power_hp, *, calibrated_airspeed_kt=0., power_basis=SINGLE_ROTOR):
    return dict(test_id=test_id, power_basis=power_basis, calibrated_airspeed_kt=calibrated_airspeed_kt,
                shaft_power_hp=shaft_power_hp, source='Independent test measurement')


class ExperimentalEvaluationTests(unittest.TestCase):
    def test_power_measurement_changes_errors_but_never_changes_the_prediction(self):
        predictor = Mock(wraps=CALCULATE)
        operating_points = {(15, 10): OPERATING_POINT}
        original, = EVALUATE([MEASUREMENT], operating_points, predictor, tolerance_pct=10)
        cp = original['cp_predicted']
        self.assertGreater(cp, 0)
        self.assertAlmostEqual(cp, original['cp_induced'] + original['cp_profile'])
        self.assertEqual(original['ct_input'], OPERATING_POINT['ct'])
        self.assertEqual(original['tip_mach_input'], OPERATING_POINT['tip_mach'])

        agreed, = EVALUATE([dict(MEASUREMENT, cp_measured=cp)], operating_points, predictor, tolerance_pct=10)
        disagreed, = EVALUATE([dict(MEASUREMENT, cp_measured=cp * 2)], operating_points, predictor, tolerance_pct=10)

        self.assertEqual(predictor.call_count, 3)
        for call in predictor.call_args_list:
            self.assertEqual(call.args, (.009208, .6901))
            self.assertEqual(call.kwargs, {})
        for field in ('cp_predicted', 'cp_induced', 'cp_profile'):
            self.assertEqual(agreed[field], original[field])
            self.assertEqual(disagreed[field], original[field])
        self.assertEqual(agreed['signed_error_pct'], 0)
        self.assertEqual(agreed['comparison_status'], 'PASS')
        self.assertAlmostEqual(disagreed['signed_error_pct'], -50)
        self.assertAlmostEqual(disagreed['absolute_error_pct'], 50)
        self.assertEqual(disagreed['comparison_status'], 'FAIL')
        self.assertEqual(SUMMARIZE([agreed], 10)['status'], 'PASS')
        self.assertEqual(SUMMARIZE([disagreed], 10)['status'], 'FAIL')

    def test_missing_independent_operating_inputs_leave_the_prediction_unavailable(self):
        cases = ({}, {(15, 10): dict(OPERATING_POINT, tip_mach=None)}, {(15, 10): dict(OPERATING_POINT, ct=None)})
        for operating_points in cases:
            with self.subTest(operating_points=operating_points):
                predictor = Mock(wraps=CALCULATE)
                rows = EVALUATE([MEASUREMENT], operating_points, predictor, tolerance_pct=10)

                predictor.assert_not_called()
                self.assertEqual(rows[0]['comparison_status'], 'UNAVAILABLE')
                self.assertIsNone(rows[0]['cp_predicted'])
                self.assertIsNone(rows[0]['signed_error_pct'])
                summary = SUMMARIZE(rows, 10)
                self.assertEqual(summary['evaluated'], 0)
                self.assertEqual(summary['unavailable'], 1)
                self.assertEqual(summary['status'], 'FAIL')

    def test_hover_prediction_responds_to_thrust_and_flags_unsupported_conditions(self):
        lower = CALCULATE(.005, .69)
        higher = CALCULATE(.01, .69)
        self.assertGreater(higher['cp_induced'], lower['cp_induced'])
        self.assertAlmostEqual(higher['cp_induced'], .01 * higher['induced_inflow_ratio'])
        self.assertGreater(higher['cp_profile'], 0)
        for ct, tip_mach in ((0, .69), (-.001, .69), (.01, 1.1)):
            with self.subTest(ct=ct, tip_mach=tip_mach):
                result = CALCULATE(ct, tip_mach)
                self.assertEqual(result['status'], 'UNSUPPORTED')
                self.assertIsNone(result['cp_predicted'])
                self.assertTrue(result['reason'])


class CustomValidationTests(unittest.TestCase):
    def test_operating_csv_rejects_reference_measurement_columns(self):
        with tempfile.TemporaryDirectory() as tmp:
            mixed = Path(tmp) / 'mixed.csv'
            mixed.write_text('test_id,rotor_rpm,shaft_power_hp\nhover,589,700\n', encoding='utf-8')
            with self.assertRaisesRegex(ValueError, r'unexpected: shaft_power_hp'):
                EXPERIMENTAL['read_validation_conditions'](mixed, ('rotor_rpm',), ('isolated_hover',))

    def test_all_predictions_are_saved_before_reference_loading_and_never_change(self):
        save = EXPERIMENTAL['save_validation_predictions']
        finish = EXPERIMENTAL['finish_validation']
        conditions = [validation_condition('baseline', HOVER_CONDITION),
                      validation_condition('higher_load', dict(HOVER_CONDITION, thrust_coefficient=.014))]
        with tempfile.TemporaryDirectory() as tmp:
            predictions = Mock(wraps=tmpe.predict_validation_condition)
            output = Path(tmp)
            folders = save(conditions, predictions, output)
            self.assertEqual(set(folders), {'baseline', 'higher_load'})
            self.assertEqual(len(set(folders.values())), 2)
            snapshots = {test_id: (folder / 'prediction.json').read_bytes() for test_id, folder in folders.items()}
            powers = {test_id: json.loads(snapshot)['shaft_power_hp'][SINGLE_ROTOR]
                      for test_id, snapshot in snapshots.items()}
            self.assertGreater(powers['baseline'], 0)
            self.assertGreater(powers['higher_load'], powers['baseline'])

            def load_references():
                for test_id, folder in folders.items():
                    self.assertEqual((folder / 'prediction.json').read_bytes(), snapshots[test_id])
                    self.assertTrue((folder / 'inputs.json').is_file())
                    self.assertTrue((folder / 'blockers.json').is_file())
                return {test_id: [power_reference(test_id, hp)] for test_id, hp in powers.items()}

            loader = Mock(side_effect=load_references)
            agreed = finish(folders, loader)
            loader.assert_called_once_with()
            changed = finish(folders, lambda: {test_id: [power_reference(test_id, hp * 2)]
                                                for test_id, hp in powers.items()})
            self.assertEqual(predictions.call_count, len(folders))
            for test_id, folder in folders.items():
                self.assertEqual((folder / 'prediction.json').read_bytes(), snapshots[test_id])
                self.assertNotIn(b'Independent test measurement', snapshots[test_id])
                original_row, = agreed[test_id]['rows']
                changed_row, = changed[test_id]['rows']
                self.assertEqual(original_row['predicted_shaft_power_hp'], powers[test_id])
                self.assertEqual(changed_row['predicted_shaft_power_hp'], powers[test_id])
                self.assertEqual(original_row['shaft_power_signed_error_pct'], 0)
                self.assertAlmostEqual(changed_row['shaft_power_signed_error_pct'], -50)
                self.assertAlmostEqual(changed_row['shaft_power_absolute_error_pct'], 50)
                self.assertIsNone(changed_row['airspeed_signed_error_pct'])

            rerun = save(conditions, tmpe.predict_validation_condition, output)
            self.assertTrue(set(folders.values()).isdisjoint(rerun.values()))
            for test_id, folder in rerun.items():
                self.assertEqual((folder / 'prediction.json').read_bytes(), snapshots[test_id])

    def test_missing_trim_power_stays_unavailable_after_reference_load(self):
        with tempfile.TemporaryDirectory() as tmp:
            folders = EXPERIMENTAL['save_validation_predictions'](
                [validation_condition('trim', TRIM_CONDITION)], tmpe.predict_validation_condition, Path(tmp))
            folder = folders['trim']
            result = read_json(folder / 'prediction.json')
            self.assertAlmostEqual(result['calibrated_airspeed_kt'], 86.4099, delta=.01)
            EXPERIMENTAL['finish_validation'](folders, lambda: {
                'trim': [power_reference('trim', 889., calibrated_airspeed_kt=90., power_basis='combined_rotor_shaft')],
            })
            report = read_json(folder / 'comparison.json')
            row, = report['rows']
            self.assertEqual(row['reference_shaft_power_hp'], 889.)
            self.assertIsNone(row['predicted_shaft_power_hp'])
            self.assertIsNone(row['shaft_power_signed_error_pct'])
            self.assertNotEqual(row['predicted_calibrated_airspeed_kt'], row['reference_calibrated_airspeed_kt'])
            self.assertFalse((folder / 'power_vs_airspeed.png').exists())

    def test_failed_reference_load_preserves_saved_prediction(self):
        def fail_to_load():
            raise ValueError('invalid reference data')

        with tempfile.TemporaryDirectory() as tmp:
            folders = EXPERIMENTAL['save_validation_predictions'](
                [validation_condition('hover', HOVER_CONDITION)], tmpe.predict_validation_condition, Path(tmp))
            path = folders['hover'] / 'prediction.json'
            snapshot = path.read_bytes()
            comparison = EXPERIMENTAL['finish_validation'](folders, fail_to_load)['hover']
            self.assertEqual(comparison['reference_status'], 'ERROR')
            self.assertIn('invalid reference data', comparison['reference_reason'])
            self.assertEqual(path.read_bytes(), snapshot)

    def test_resolved_rotor_calculates_combined_power_only_with_both_rotors(self):
        rotor = dict(shaft_omega_rad_s=50., effective_tip_speed_mps=150., q6_n=800.,
                     mu=.2, total_inflow=.1, induced_inflow=.04, inflow_distribution=.5,
                     cs2=.03, cc1=0., cc3=0., lateral_cyclic_rad=0., longitudinal_cyclic_rad=0.,
                     longitudinal_flap_rad=0., lateral_flap_rad=0., p_hat=0., q_hat=0.,
                     profile_drag_factor=.002)
        air_data = dict(model='resolved_rotor', true_airspeed_mps=math.hypot(30, 9),
                        static_pressure_pa=101325., temperature_c=15.)
        left_only = dict(air_data, **{f'left_{key}': value for key, value in rotor.items()})
        full_state = dict(left_only, **{f'right_{key}': value for key, value in rotor.items()})
        left_prediction = tmpe.predict_validation_condition(left_only)
        full_prediction = tmpe.predict_validation_condition(full_state)
        left_power = left_prediction['shaft_power_hp']['left_rotor_shaft']
        self.assertGreater(left_power, 0)
        self.assertIsNone(left_prediction['shaft_power_hp']['right_rotor_shaft'])
        self.assertIsNone(left_prediction['shaft_power_hp']['combined_rotor_shaft'])
        self.assertIn('right_q6_n', left_prediction['missing_variables'])
        self.assertAlmostEqual(full_prediction['shaft_power_hp']['combined_rotor_shaft'], 2 * left_power)
        self.assertEqual(full_prediction['power_status']['combined_rotor_shaft'], 'PROVISIONAL')
        self.assertAlmostEqual(full_prediction['calibrated_airspeed_kt'], math.hypot(30, 9) * 3600 / 1852, places=4)


class CustomValidationCLITests(unittest.TestCase):
    def test_interactive_measurement_prompt_follows_prediction_persistence(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp)
            replies = {'Simulation mode': '2', 'Operating conditions': '1', 'Test ID': 'manual-hover',
                       'Power model': '2', 'rotor_rpm': '589', 'temperature_c': '15', 'air_density_kg_m3': '1.225',
                       'thrust_coefficient': '.01', 'Operating input source': 'Bench setup log',
                       'Measured power basis': '1', 'calibrated_airspeed_kt': '0', 'shaft_power_hp': '800',
                       'Measurement source': 'Independent dynamometer'}

            def answer(prompt):
                if prompt.startswith('Reference measurements'):
                    prediction, = output.rglob('prediction.json')
                    self.assertGreater(read_json(prediction)['shaft_power_hp'][SINGLE_ROTOR], 0)
                    self.assertFalse((prediction.parent / 'comparison.json').exists())
                    return '3'
                return next((value for label, value in replies.items() if prompt.startswith(label)), '')

            with (patch.object(sys.stdin, 'isatty', return_value=True), patch('builtins.input', side_effect=answer),
                  redirect_stdout(StringIO())):
                self.assertEqual(tmpe.main(['--output-dir', str(output)]), 0)
            inputs_path, = output.rglob('inputs.json')
            inputs = read_json(inputs_path)
            self.assertEqual((inputs['test_id'], inputs['sources']['rotor_rpm']), ('manual-hover', 'Bench setup log'))
            row, = read_json(inputs_path.with_name('comparison.json'))['rows']
            self.assertEqual((row['reference_shaft_power_hp'], row['reference_source']), (800., 'Independent dynamometer'))

    def test_batch_import_joins_separate_reference_csv_by_test_id(self):
        with tempfile.TemporaryDirectory() as tmp:
            output = Path(tmp).resolve()
            conditions = output / 'conditions.csv'
            conditions.write_text(
                'test_id,model,rotor_rpm,thrust_coefficient,temperature_c,air_density_kg_m3\n'
                'lower,isolated_hover,589,.008,15,1.225\n'
                'higher,isolated_hover,589,.012,15,1.225\n', encoding='utf-8')
            references = output / 'reference.csv'
            references.write_text(
                'test_id,power_basis,calibrated_airspeed_kt,shaft_power_hp,source\n'
                'higher,single_rotor_shaft,0,900,Test reference B\n'
                'lower,single_rotor_shaft,0,700,Test reference A\n', encoding='utf-8')
            completed = subprocess.run(
                [sys.executable, str(ENGINE), '--mode', 'experimental', '--non-interactive',
                 '--validation-inputs', str(conditions), '--validation-reference', str(references),
                 '--output-dir', str(output)], cwd=output, stdin=subprocess.DEVNULL,
                capture_output=True, text=True, timeout=60,
                env=dict(os.environ, MPLCONFIGDIR=os.environ.get('MPLCONFIGDIR', str(output / '.mplconfig'))),
            )
            self.assertEqual(completed.returncode, 0, completed.stderr + completed.stdout)
            folders = {read_json(path)['test_id']: path.parent for path in output.rglob('inputs.json')}
            self.assertEqual(set(folders), {'lower', 'higher'})
            batch_index, = output.rglob('tests.csv')
            with batch_index.open(encoding='utf-8', newline='') as stream:
                indexed_folders = {row['test_id']: Path(row['output_directory']) for row in csv.DictReader(stream)}
            self.assertEqual(indexed_folders, folders)
            if importlib.util.find_spec('matplotlib'):
                self.assertTrue(batch_index.with_name('power_vs_airspeed.png').is_file())
            for test_id, hp, source in (('lower', 700., 'Test reference A'), ('higher', 900., 'Test reference B')):
                folder = folders[test_id]
                self.assertIn('conditions.csv', json.dumps(read_json(folder / 'inputs.json')))
                row, = read_json(folder / 'comparison.json')['rows']
                self.assertEqual(row['predicted_calibrated_airspeed_kt'], 0)
                self.assertEqual(row['reference_shaft_power_hp'], hp)
                self.assertEqual(row['reference_source'], source)
                with (folder / 'percentage_errors.csv').open(encoding='utf-8', newline='') as stream:
                    error, = csv.DictReader(stream)
                self.assertAlmostEqual(float(error['shaft_power_signed_error_pct']),
                                       100 * (row['predicted_shaft_power_hp'] - hp) / hp)
                if importlib.util.find_spec('matplotlib'):
                    for filename in ('power_vs_airspeed.png', 'calculated_states.png'):
                        with (folder / filename).open('rb') as stream:
                            self.assertEqual(stream.read(8), b'\x89PNG\r\n\x1a\n')


class IsolatedHoverRegressionCLITests(unittest.TestCase):
    def run_tmpe(self, output, *arguments):
        environment = dict(os.environ, MPLCONFIGDIR=str(output / '.mplconfig'))
        return subprocess.run(
            [sys.executable, str(ENGINE), '--xv15-hover-regression', '--output-dir', str(output), *arguments],
            cwd=output, env=environment, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=60,
        )

    @unittest.skipUnless(importlib.util.find_spec('matplotlib'), 'Experimental PNG requires Matplotlib')
    def test_terminal_writes_real_predictions_and_reports_pass_fail(self):
        for tolerance in ('0.000001', '1000'):
            with self.subTest(tolerance=tolerance), tempfile.TemporaryDirectory() as tmp:
                output = Path(tmp)
                result = self.run_tmpe(output, '--cp-tolerance-pct', tolerance)
                self.assertIn(result.returncode, (0, 1), result.stderr)
                run_dir, = output.glob('tmpe_experimental_*')
                with (run_dir / 'points.csv').open(encoding='utf-8', newline='') as stream:
                    rows = list(csv.DictReader(stream))
                self.assertEqual(len(rows), 186)
                evaluated = [row for row in rows if row['comparison_status'] in ('PASS', 'FAIL')]
                self.assertTrue(evaluated)
                self.assertGreater(len({row['cp_predicted'] for row in evaluated}), 1)
                known = next(row for row in rows if (row['run'], row['point']) == ('14', '15'))
                self.assertEqual(float(known['cp_measured']), .000241)
                self.assertEqual(known['comparison_status'], 'UNSUPPORTED')
                self.assertEqual(known['cp_predicted'], '')
                self.assertTrue(all(row['operating_source_page'] for row in evaluated))
                with (run_dir / 'power_coefficient_comparison.png').open('rb') as stream:
                    self.assertEqual(stream.read(8), b'\x89PNG\r\n\x1a\n')
                summary = (run_dir / 'summary.txt').read_text(encoding='utf-8')
                self.assertIn('Table A-2', summary)
                self.assertIn('TM-86833', summary)
                failed = any(row['comparison_status'] in ('FAIL', 'UNAVAILABLE') for row in rows)
                self.assertEqual(result.returncode, int(failed), result.stdout)
                if tolerance == '0.000001':
                    self.assertEqual(result.returncode, 1)
                else:
                    self.assertTrue(all(row['comparison_status'] == 'PASS' for row in evaluated))

    def test_terminal_rejects_invalid_tolerance_and_custom_operating_overrides(self):
        for arguments, option in ((('--cp-tolerance-pct', 'nan'), '--cp-tolerance-pct'),
                                  (('--wind-speed', '2'), '--wind-speed')):
            with self.subTest(arguments=arguments), tempfile.TemporaryDirectory() as tmp:
                output = Path(tmp)
                result = self.run_tmpe(output, *arguments)
                self.assertEqual(result.returncode, 2, result.stdout)
                self.assertIn(option, result.stderr)
                self.assertFalse(list(output.glob('tmpe_experimental_*')))


if __name__ == '__main__':
    unittest.main()

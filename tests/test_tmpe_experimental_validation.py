"""Check the isolated XV-15 experimental mode and its held-out measurements."""

import csv
import importlib.util
import os
from pathlib import Path
import runpy
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock

from test_tmpe import tmpe


ENGINE = Path(tmpe.__file__)
EXPERIMENTAL = runpy.run_path(str(ENGINE.with_name('tmpe_experimental_validation.py')))
EVALUATE = EXPERIMENTAL['evaluate_xv15_experimental']
SUMMARIZE = EXPERIMENTAL['summarize_xv15_experimental']
CALCULATE = tmpe.calculate_xv15_isolated_hover
MEASUREMENT = dict(run=15, point=10, tip_speed_fps=768.4, tip_mach=.6900,
                   collective_deg_reported=6., ct_measured=.009207, cp_measured=.000796)
OPERATING_POINT = dict(ct=.009208, tip_mach=.6901, source_page=16)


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


class ExperimentalCLITests(unittest.TestCase):
    def run_tmpe(self, output, *arguments):
        environment = dict(os.environ, MPLCONFIGDIR=str(output / '.mplconfig'))
        return subprocess.run(
            [sys.executable, str(ENGINE), '--mode', 'experimental', '--output-dir', str(output), *arguments],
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

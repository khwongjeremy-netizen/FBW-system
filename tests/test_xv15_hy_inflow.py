"""Rotor inflow equation checks with synthetic operating conditions."""

import math
from pathlib import Path
import runpy
import unittest


MODULE = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'MY_physics_engine' / 'xv15_hy_inflow.py'))


class XV15InflowTests(unittest.TestCase):
    def test_distribution_uses_sideslip_and_saturates_at_upper_breakpoint(self):
        calculate = MODULE['calculate_xv15_inflow_distribution']
        missing, reason = calculate(.15, 0)
        self.assertIsNone(missing)
        self.assertIn('UNRESOLVED', reason)

        coefficients = (.1, .2, .5, 2, .2)
        for mu, expected in ((0, .5), (.1, .5), (.15, .6), (.2, .7), (.3, .7)):
            value, reason = calculate(mu, 0, coefficients=coefficients)
            self.assertAlmostEqual(value, expected)
            self.assertEqual(reason, '')
        self.assertAlmostEqual(calculate(.15, math.pi / 2, coefficients=coefficients)[0], .3)

    def test_report_inflow_uses_documented_denominator_and_neutral_ground_factor(self):
        calculate = MODULE['calculate_xv15_induced_inflow']
        thrust, dn, loss, mu, ambient_inflow = 20, 1000, .9, .18, .04
        inputs = dict(thrust_n=thrust, dn_n=dn, tip_loss_factor=loss, mu=mu, lambda_zero=ambient_inflow,
                      ground_effect_factor=1, washout=None, side_by_side_factor=.05, tandem_factor=.02)
        induced, iterations, status, reason = calculate(**inputs, report_equation=True)
        self.assertEqual((status, reason), ('CONVERGED', ''))
        self.assertTrue(1 <= iterations <= 20)
        self.assertEqual(calculate(**inputs)[2], 'UNAVAILABLE')

        q3 = thrust / (2 * loss**2 * dn)
        total = ambient_inflow + induced
        correction = (.6 * q3**1.5 * (q3 - (8 / 3) * total * abs(total))
                      / ((q3 + 8 * mu**2) * (q3 + 8 * total**2)))
        denominator = math.sqrt(mu**2 + .866 * total**2) + correction
        expected = q3 * (1 + .05 + .02) / denominator
        self.assertAlmostEqual(induced, expected, delta=.00001 + .001 * abs(induced))

    def test_corrections_leave_unverified_lookup_blank_and_keep_neutral_branches(self):
        calculate = MODULE['calculate_xv15_inflow_corrections']
        values, reasons = calculate(radius_m=2, hub_height_m={'left': 2}, body_u_mps=6, body_v_mps=1,
                                    left_hub_body_mps=(6, 1, 0), right_hub_body_mps=(6, 1, 0),
                                    right_omega_rad_s=50)
        self.assertAlmostEqual(values['left']['ground_effect_factor'], 1 - 1.5629 * math.exp(-2.9119 / 2))
        self.assertEqual(values['left']['side_by_side_factor'], 0)
        self.assertEqual(values['right']['tandem_factor'], 0)
        self.assertIsNone(values['left']['tandem_factor'])
        self.assertIn('UNRESOLVED', reasons['left']['tandem_factor'])
        self.assertIsNone(values['left']['washout'])

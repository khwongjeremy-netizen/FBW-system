"""Rotor inflow equation checks with synthetic operating conditions."""

import math
from pathlib import Path
import runpy
import unittest


MODULE = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'MY_physics_engine' / 'xv15_hy_inflow.py'))


class XV15InflowTests(unittest.TestCase):
    def test_distribution_uses_sideslip_and_saturates_at_upper_breakpoint(self):
        calculate = MODULE['calculate_xv15_inflow_distribution']
        value, reason = calculate(.15, 0)
        self.assertAlmostEqual(value, 17.807 * .1067 - .561 * (.15 - .1067))
        self.assertEqual(reason, '')

        coefficients = (.1, .2, .5, 2, .2)
        for mu, expected in ((0, 0), (.05, .025), (.1, .05), (.15, .15), (.2, .25), (.3, .25)):
            value, reason = calculate(mu, 0, coefficients=coefficients)
            self.assertAlmostEqual(value, expected)
            self.assertEqual(reason, '')
        self.assertAlmostEqual(calculate(.15, math.pi / 2, coefficients=coefficients)[0], .12)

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
        correction = (.6 * q3**1.5 * (q3 + (8 / 3) * total * abs(total))
                      / ((q3 + 8 * mu**2) * (q3 + 8 * total**2)))
        denominator = math.sqrt(mu**2 + .866 * total**2) + correction
        expected = q3 * (1 + .05 + .02) / denominator
        self.assertAlmostEqual(induced, expected, delta=.0001 + .001 * abs(induced))

    def test_corrections_use_report_tables_and_keep_neutral_branches(self):
        calculate = MODULE['calculate_xv15_inflow_corrections']
        values, reasons = calculate(radius_m=2, hub_height_m={'left': 2}, body_u_mps=6, body_v_mps=1,
                                    left_hub_body_mps=(6, 1, 0), right_hub_body_mps=(6, 1, 0),
                                    right_omega_rad_s=50)
        self.assertAlmostEqual(values['left']['ground_effect_factor'], 1 - 1.5629 * math.exp(-2.9119 / 2))
        self.assertAlmostEqual(values['left']['side_by_side_factor'], -.002)
        self.assertEqual(values['right']['tandem_factor'], 0)
        self.assertAlmostEqual(values['left']['tandem_factor'], .16 * .01 / .0455)
        self.assertEqual(reasons['left']['tandem_factor'], '')
        self.assertAlmostEqual(values['left']['washout'], math.exp(-.08 * math.hypot(6, 1) / .3048))
        self.assertIsNone(values['right']['ground_effect_factor'])
        self.assertIn('hub height', reasons['right']['ground_effect_factor'])

        values, reasons = calculate(radius_m=2, hub_height_m={}, body_u_mps=40, body_v_mps=-35,
                                    left_hub_body_mps=(40, -35, 0), right_hub_body_mps=(40, -35, 0),
                                    right_omega_rad_s=50)
        self.assertEqual(values['left']['ground_effect_factor'], 1)
        self.assertEqual(values['right']['tandem_factor'], 0)
        self.assertIsNone(values['left']['side_by_side_factor'])
        self.assertIn('outside 0–0.3', reasons['left']['side_by_side_factor'])

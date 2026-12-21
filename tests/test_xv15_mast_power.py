"""Steady rotor shaft-power checks for the isolated A-31 benchmark."""

import contextlib
import io
import math
from pathlib import Path
import runpy
import unittest
from unittest.mock import patch


ENGINE_DIR = Path(__file__).resolve().parents[1] / 'MY_physics_engine'
TMPE = runpy.run_path(str(ENGINE_DIR / 'tiltrotor_modeling_physics_engine_TMPE.py'))
CALCULATE = TMPE['calculate_xv15_shaft_power']
BENCHMARK = TMPE['XV15_TRIM_BENCHMARK']['evaluate_xv15_trim_benchmark']
WATTS_PER_SHP = 550 * .3048 * .45359237 * 9.80665


class RotorShaftPowerTests(unittest.TestCase):
    def setUp(self):
        self.operating_point = dict(
            shaft_omega_rad_s=50, effective_tip_speed_mps=150, q6_n=800,
            mu=.2, total_inflow=.1, induced_inflow=.04, inflow_distribution=.5,
            cs2=.03, cc1=0, cc3=0, lateral_cyclic_rad=0, longitudinal_cyclic_rad=0,
            longitudinal_flap_rad=0, lateral_flap_rad=0, p_hat=0, q_hat=0,
            profile_drag_factor=.002,
        )

    def test_steady_lift_and_profile_terms_and_mechanical_conversion(self):
        result = CALCULATE(**self.operating_point)
        lift_power = 360.0  # Q6 * effective tip speed * CS2 * lambda.
        profile_power = 240 * math.sqrt(1 + (4 * .1 / 3)**2) * (.75 + 2 * .2**2 / 3)
        total_power = lift_power + profile_power
        self.assertEqual(result['status'], 'PROVISIONAL')
        self.assertAlmostEqual(result['lift_power_w'], lift_power)
        self.assertAlmostEqual(result['profile_power_w'], profile_power)
        self.assertAlmostEqual(result['shaft_power_w'], total_power)
        self.assertAlmostEqual(result['shaft_power_shp'], total_power / WATTS_PER_SHP)
        self.assertAlmostEqual(result['shaft_torque_nm'], total_power / 50)

        slower_shaft = CALCULATE(**(self.operating_point | {'shaft_omega_rad_s': 25}))
        self.assertAlmostEqual(slower_shaft['shaft_power_w'], total_power)
        self.assertAlmostEqual(slower_shaft['shaft_torque_nm'], total_power / 25)

    def test_signed_rate_flap_and_cyclic_terms(self):
        inputs = self.operating_point | dict(
            cc1=.2, cc3=.15, lateral_cyclic_rad=.03, longitudinal_cyclic_rad=-.04,
            longitudinal_flap_rad=.05, lateral_flap_rad=.04, p_hat=.01, q_hat=-.02,
            coning_rad=.04, delta3_tan=.1,
        )
        result = CALCULATE(**inputs)
        # Hand-evaluated A-32 terms at the resolved wind-mast inputs above.
        self.assertAlmostEqual(result['lift_power_w'], 148.844)
        self.assertAlmostEqual(result['profile_power_w'], 188.0883295069)
        for missing in ('coning_rad', 'delta3_tan'):
            with self.subTest(missing=missing):
                unresolved = CALCULATE(**(inputs | {missing: None}))
                self.assertEqual(unresolved['status'], 'UNAVAILABLE')
                self.assertIsNone(unresolved['shaft_power_w'])

    def test_missing_or_invalid_inputs_leave_power_and_torque_unavailable(self):
        for key, value in (('cc3', None), ('mu', math.nan), ('shaft_omega_rad_s', 0)):
            with self.subTest(key=key, value=value):
                result = CALCULATE(**(self.operating_point | {key: value}))
                self.assertEqual(result['status'], 'UNAVAILABLE')
                self.assertTrue(result['reason'])
                for quantity in ('shaft_power_w', 'shaft_power_shp', 'shaft_torque_nm'):
                    self.assertIsNone(result[quantity])


class A31ShaftPowerBenchmarkTests(unittest.TestCase):
    def setUp(self):
        self.aircraft = TMPE['Aircraft']()

    def evaluate(self, **options):
        return BENCHMARK(
            self.aircraft, TMPE['XV15RotorInputs'], TMPE['XV15RotorOperatingPoint'],
            TMPE['XV15InPlaneState'], TMPE['calculate_xv15_rotor_flow'],
            TMPE['XV15_LATERAL_MAST_TILT_DEG'], TMPE['XV15_MAST_TILT_SOURCE'],
            blade_inputs=TMPE['xv15_gtrs_blade_inputs'](self.aircraft), use_report_geometry=True,
            **options,
        )

    def test_reported_power_torque_and_coefficient_are_held_out_of_estimate(self):
        self.assertFalse(self.evaluate().get('shaft_power'))
        results = self.evaluate(calculate_shaft_power=CALCULATE)['shaft_power']
        references = BENCHMARK.__globals__['TRIM_ROTORS']
        with patch.dict(references['left'], {'power_shp': '700', 'torque_ft_lbf': '4000', 'cp': '0.0002'}):
            changed_reference = self.evaluate(calculate_shaft_power=CALCULATE)['shaft_power']

        omega = 589 * math.tau / 60
        self.assertEqual(set(results), {'left', 'right'})
        for side, result in results.items():
            with self.subTest(side=side):
                self.assertEqual(result['status'], 'PROVISIONAL')
                self.assertGreater(result['shaft_power_shp'], 0)
                self.assertAlmostEqual(result['shaft_torque_nm'] * omega, result['shaft_power_w'])
                self.assertAlmostEqual(result['shaft_power_w'] / WATTS_PER_SHP, result['shaft_power_shp'])
                self.assertAlmostEqual(result['reference_shp'], 540.4)
                self.assertAlmostEqual(result['reference_torque_ft_lbf'], 4819)
                for key in ('shaft_power_w', 'shaft_power_shp', 'shaft_torque_nm', 'shaft_torque_ft_lbf',
                            'lift_power_w', 'profile_power_w'):
                    self.assertEqual(result[key], changed_reference[side][key])
        self.assertEqual(changed_reference['left']['reference_shp'], 700)
        self.assertEqual(changed_reference['left']['reference_torque_ft_lbf'], 4000)
        self.assertNotEqual(results['left']['power_error_pct'], changed_reference['left']['power_error_pct'])
        self.assertNotEqual(results['left']['torque_error_pct'], changed_reference['left']['torque_error_pct'])

    def test_both_benchmark_aliases_print_the_power_comparison(self):
        reports = []
        for args in (['--trim-benchmark'], ['--mode', 'benchmark']):
            with contextlib.redirect_stdout(io.StringIO()) as output:
                TMPE['main'](args)
            reports.append(output.getvalue())
        self.assertEqual(reports[0], reports[1])
        self.assertIn('shaft power', reports[0].lower())
        self.assertIn('provisional', reports[0].lower())
        self.assertIn('540.4', reports[0])


if __name__ == '__main__':
    unittest.main()

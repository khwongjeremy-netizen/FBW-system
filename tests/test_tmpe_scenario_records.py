"""Verify that the terminal modes save the evaluated scenario and its diagnostics."""

import contextlib
import csv
import io
from pathlib import Path
import runpy
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
ENGINE = ROOT / 'MY_physics_engine' / 'tiltrotor_modeling_physics_engine(TMPE).py'
TMPE = runpy.run_path(str(ENGINE))


def rows(path):
    with path.open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


class ScenarioRecordsTests(unittest.TestCase):
    def run_scenario(self, output, *options):
        stream = io.StringIO()
        with contextlib.redirect_stdout(stream):
            status = TMPE['main'](['--mode', 'custom', '--non-interactive', '--no-animate',
                                   '--output-dir', str(output), *options])
        return status, stream.getvalue()

    def test_custom_records_share_values_and_keep_preceding_run(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            options = ('--wind-speed', '4', '--wind-from', '270', '--air-density', '1.18', '--temperature', '12',
                       '--ground-elevation', '640', '--start-position', '10:20:100', '--start-attitude', '1:2:90',
                       '--start-velocity', '0:24:1', '--phase1-duration', '.23', '--conversion-duration', '.34',
                       '--phase2-duration', '.41')
            status, terminal = self.run_scenario(output, *options)
            self.assertEqual(status, 0)
            run, = output.iterdir()
            audit_path = run / 'flight_audit.csv'
            original = audit_path.read_bytes()
            self.assertEqual(self.run_scenario(output, *options)[0], 0)
            self.assertEqual(len(list(output.iterdir())), 2)
            self.assertEqual(audit_path.read_bytes(), original)
            audit = rows(audit_path)
            inputs = {row['parameter']: row for row in rows(run / 'run_inputs.csv')}

            self.assertIn('0.23 + 0.34 + 0.41 = 0.98 s', terminal)
            density = inputs['Air density']
            self.assertEqual(density['source'], '--air-density')
            self.assertEqual(density['default_value'], '1.225')
            self.assertEqual(density['applicable_phase'], 'All phases')
            self.assertEqual(density['validation_status'], 'VALID')
            self.assertEqual(density['value'], audit[0]['air_density_kg_m3'])
            self.assertEqual(float(audit[0]['altitude_msl_m']), 740)
            self.assertEqual(float(audit[0]['air_east_mps']), 20)
            self.assertAlmostEqual(float(audit[-1]['simulation_time_s']), .98)
            by_index = {row['sample_index']: row for row in audit}
            for name in ('stage2_aero.csv', 'stage2_rotors.csv', 'stage2_checkpoints.csv'):
                exported_rows = rows(run / name)
                self.assertTrue(exported_rows)
                for exported in exported_rows:
                    sample = by_index[exported['sample_index']]
                    for field in ('run_id', 'phase', 'simulation_time_s', 'wind_east_mps', 'air_density_kg_m3',
                                  'height_agl_m', 'altitude_msl_m', 'heading_deg'):
                        self.assertEqual(exported[field], sample[field], (name, field))

    def test_strict_out_of_coverage_writes_blockers_without_advancing_motion(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            status, terminal = self.run_scenario(
                output, '--physics-mode', 'strict', '--pitch-mode', 'nasa-trim',
                '--ground-elevation', '640', '--start-position', '11:22:100', '--start-attitude', '0:0:90',
                '--start-velocity', '0:155:0', '--phase1-duration', '.23', '--conversion-duration', '.34',
                '--phase2-duration', '.41',
            )
            self.assertEqual(status, 1)
            self.assertIn('FLIGHT RESULTS — BLOCKED', terminal)
            run, = output.iterdir()
            audit = rows(run / 'flight_audit.csv')
            strict, = rows(run / 'stage2_strict_physics_mode.csv')
            blocker, = rows(run / 'stage2_blockers.csv')
            self.assertEqual(strict, audit[-1])
            self.assertEqual(strict['phase'], 'Phase 2')
            self.assertEqual(blocker['sample_index'], strict['sample_index'])
            self.assertIn('outside digitized coverage', blocker['missing_inputs'])
            self.assertEqual(strict['lift_n'], '')
            self.assertEqual(strict['left_rotor_t_n'], '')
            self.assertEqual(strict['total_body_fx_n'], '')
            self.assertAlmostEqual(float(strict['simulation_time_s']), .34)
            self.assertTrue(all(float(row['north_distance_m']) == 11 and float(row['east_distance_m']) == 22
                                and float(row['altitude_msl_m']) == 740 for row in audit))

    def test_collective_baseline_uses_configured_pitch(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            fixture = ROOT / 'tests' / 'fixtures' / 'collective_illustrative.json'
            status, _ = self.run_scenario(output, '--rotor-model', 'collective', '--collective-pitch', '6',
                                          '--collective-config', str(fixture), '--start-position', '0:0:100',
                                          '--phase1-duration', '.1', '--conversion-duration', '.1',
                                          '--phase2-duration', '.1')
            self.assertEqual(status, 0)
            run, = output.iterdir()
            first = rows(run / 'flight_audit.csv')[0]
            inputs = {row['parameter']: row for row in rows(run / 'run_inputs.csv')}
            self.assertAlmostEqual(float(first['rotor_baseline_ct']), .011)
            self.assertEqual(first['rotor_model'], 'collective')
            self.assertIn('ILLUSTRATIVE', first['rotor_baseline_ct_status'])
            self.assertEqual(inputs['Effective baseline CT']['value'], first['rotor_baseline_ct'])

    def test_external_polar_feeds_geometric_wing_loads_in_strict_audit(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            polar = root / 'supplied.csv'
            polar.write_text('alpha_deg,cl,cd\n-10,0.5,0.1\n10,0.5,0.1\n', encoding='utf-8')
            output = root / 'runs'
            status, _ = self.run_scenario(output, '--physics-mode', 'strict', '--aero-polar', str(polar),
                                          '--start-position', '0:0:100', '--start-velocity', '50:0:0',
                                          '--phase1-duration', '.1', '--conversion-duration', '.1',
                                          '--phase2-duration', '.1')
            self.assertEqual(status, 1)
            run, = output.iterdir()
            sample, = rows(run / 'stage2_aero.csv')
            inputs = {row['parameter']: row for row in rows(run / 'run_inputs.csv')}
            self.assertEqual(sample['cl_lookup_kind'], 'user table interpolated')
            self.assertEqual(sample['aero_source'], str(polar))
            self.assertAlmostEqual(float(sample['cl']), .5)
            self.assertAlmostEqual(float(sample['cd']), .1)
            self.assertAlmostEqual(float(sample['lift_n']), float(sample['q_pa']) * float(sample['aero_reference_area_m2']) * .5)
            self.assertEqual(inputs['External wing polar data']['status'], 'USER-SUPPLIED / UNVALIDATED')


if __name__ == '__main__':
    unittest.main()

"""External XV-15 isolated-hover comparison for TMPE's experimental mode."""

from collections import Counter
import csv
import math
from pathlib import Path
import runpy
from tempfile import mkdtemp


TABLE_SOURCE = 'https://ntrs.nasa.gov/api/citations/20180000109/downloads/20180000109.pdf#page=74'
INPUT_SOURCE = 'https://ntrs.nasa.gov/api/citations/19860005773/downloads/19860005773.pdf'
MODEL_SOURCE = 'https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=88'
DEFAULT_CP_TOLERANCE_PCT = 15.0

MEASUREMENT_FIELDS = ('tip_speed_fps', 'tip_mach', 'collective_deg_reported', 'ct_measured', 'cp_measured')
OPERATING_FIELDS = ('ct', 'tip_mach', 'source_page', 'source_pdf_page')
PREDICTION_FIELDS = ('cp_predicted', 'cp_induced', 'cp_profile', 'induced_inflow_ratio', 'inflow_iterations',
                     'inflow_status', 'blade_drag_coefficient', 'solidity')
OUTPUT_FIELDS = (
    'run', 'point', *MEASUREMENT_FIELDS, 'ct_input', 'tip_mach_input', 'ct_input_minus_table_a2',
    'measurement_source', 'operating_source', 'operating_source_page', 'operating_match_status', *PREDICTION_FIELDS,
    'cp_error', 'signed_error_pct', 'absolute_error_pct', 'tolerance_pct',
    'prediction_status', 'comparison_status', 'reason',
)


def read_experimental_data(path, fields):
    """Read numeric NASA records keyed by test run and point."""
    data = {}
    with path.open(encoding='utf-8', newline='') as stream:
        reader = csv.DictReader(stream)
        required = {'run', 'point', *fields}
        if not required.issubset(reader.fieldnames or ()):
            raise ValueError(f'{path.name} requires columns {", ".join(sorted(required))}')
        converters = {field: int if field.startswith('source_') else float for field in fields}
        for row in reader:
            try:
                key = (int(row['run']), int(row['point']))
                values = {field: convert(row[field]) if row[field] else None for field, convert in converters.items()}
            except (TypeError, ValueError) as exc:
                raise ValueError(f'{path.name} line {reader.line_num} contains invalid data') from exc
            if key in data or any(value is not None and not math.isfinite(value) for value in values.values()):
                raise ValueError(f'{path.name} line {reader.line_num} has a duplicate point or nonfinite data')
            data[key] = dict(values, run=key[0], point=key[1])
    return data


def evaluate_xv15_experimental(measurements, operating_points, calculate_hover, *, tolerance_pct):
    """Compare holdout power to TMPE results at independently documented loading and tip Mach."""
    if not math.isfinite(tolerance_pct) or tolerance_pct < 0:
        raise ValueError('Power coefficient tolerance must be finite and nonnegative')
    rows = []
    for measured in measurements:
        conditions = operating_points.get((measured['run'], measured['point']), {})
        ct = conditions.get('ct')
        tip_mach = conditions.get('tip_mach')
        source_page = conditions.get('source_page')
        pdf_page = conditions.get('source_pdf_page')
        row = dict(measured, ct_input=ct, tip_mach_input=tip_mach, tolerance_pct=tolerance_pct,
                   measurement_source=TABLE_SOURCE, operating_source=f'{INPUT_SOURCE}#page={pdf_page}' if pdf_page else INPUT_SOURCE,
                   operating_source_page=source_page, operating_match_status='UNAVAILABLE',
                   prediction_status='UNAVAILABLE', comparison_status='UNAVAILABLE',
                   ct_input_minus_table_a2=None, **dict.fromkeys(PREDICTION_FIELDS),
                   cp_error=None, signed_error_pct=None, absolute_error_pct=None)
        rows.append(row)

        if ct is None or tip_mach is None or source_page is None:
            if measured['ct_measured'] is not None and measured['ct_measured'] <= 0:
                row.update(prediction_status='UNSUPPORTED', comparison_status='UNSUPPORTED',
                           reason='Table A-2 indicates nonpositive thrust, outside the positive-thrust hover model.')
            else:
                row['reason'] = 'Missing matched TM-86833 thrust coefficient, tip Mach or source page.'
            continue

        # Match the run, point and tip Mach. Preserve the original thrust
        # reading and flag discrepancies against the later compilation.
        if measured['tip_mach'] is None or abs(tip_mach - measured['tip_mach']) > 1e-4 + 1e-12:
            row.update(operating_match_status='MISMATCH',
                       reason='TM-86833 tip Mach does not agree with the Table A-2 point within print precision.')
            continue
        if measured['ct_measured'] is not None:
            ct_difference = ct - measured['ct_measured']
            row.update(ct_input_minus_table_a2=ct_difference,
                       operating_match_status='THRUST DIFFERS' if abs(ct_difference) > 1e-6 + 1e-12 else 'MATCHED')

        predicted = calculate_hover(ct, tip_mach)
        row.update({field: predicted.get(field) for field in PREDICTION_FIELDS})
        row['prediction_status'] = predicted['status']
        if predicted['status'] != 'CALCULATED':
            row.update(comparison_status=predicted['status'], reason=predicted['reason'])
            continue

        # Measurement is read here, after the engine call, for scoring only.
        measured_cp = measured['cp_measured']
        predicted_cp = predicted['cp_predicted']
        if measured_cp is None or measured_cp <= 0:
            row['reason'] = 'A positive measured power coefficient is required for percentage error.'
            continue
        if predicted_cp is None or not math.isfinite(predicted_cp) or predicted_cp <= 0:
            row['reason'] = 'TMPE did not return a finite, positive power coefficient.'
            continue
        error = predicted_cp - measured_cp
        signed_error_pct = 100 * (error / measured_cp)
        absolute_error_pct = abs(signed_error_pct)
        passed = absolute_error_pct <= tolerance_pct
        row.update(cp_error=error, signed_error_pct=signed_error_pct, absolute_error_pct=absolute_error_pct,
                   comparison_status='PASS' if passed else 'FAIL',
                   reason='' if passed else 'Absolute power coefficient error exceeds the configured tolerance.')
    return rows


def summarize_xv15_experimental(rows, tolerance_pct):
    counts = Counter(row['comparison_status'] for row in rows)
    errors = [row['absolute_error_pct'] for row in rows if row['absolute_error_pct'] is not None]
    evaluated = len(errors)
    coverage_passed = evaluated > 0 and counts['UNAVAILABLE'] == 0
    tolerance_passed = evaluated > 0 and all(error <= tolerance_pct for error in errors)
    return dict(status='PASS' if coverage_passed and tolerance_passed else 'FAIL', total=len(rows),
                evaluated=evaluated, passed=counts['PASS'], failed=counts['FAIL'],
                unsupported=counts['UNSUPPORTED'], unavailable=counts['UNAVAILABLE'],
                coverage_passed=coverage_passed, tolerance_passed=tolerance_passed,
                mean_absolute_error_pct=math.fsum(errors) / evaluated if errors else None,
                max_absolute_error_pct=max(errors, default=None))


def experimental_report(rows, tolerance_pct, summary):
    report = [
        'TMPE external experimental validation | XV-15 isolated rotor hover',
        f'Measured power coefficient from NASA CR-2017-219486 Table A-2, pp. 66–69 | {TABLE_SOURCE}',
        f'Operating inputs from NASA TM-86833 Appendix A, matched by run, point and tip Mach | {INPUT_SOURCE}',
        f'Isolated-hover limit of TMPE’s NASA CR-166536 inflow and profile model | {MODEL_SOURCE}',
        '',
        'The comparison uses the original report’s thrust coefficient and tip Mach as operating inputs.',
        'Measured power enters only the comparison. The target is the wind-corrected power coefficient.',
        'CT = T / [rho A (Omega R)^2]. CP = P / [rho A (Omega R)^3].',
        'The calculation works in coefficient space. Density and RPM are unnecessary for normalized power.',
        'Reported collective is an actuator-derived reading. Absolute blade pitch, cyclic and flap states',
        'are unresolved for a control-driven replay. The hover calculation uses axisymmetric inflow.',
        'Forward flight, climb, transition, ground-effect corrections, installation effects and detailed',
        'blade stall are outside this comparison. Positive-thrust points with missing or conflicting',
        'operating data count as unavailable. Unsupported rows have no prediction or error.',
        '',
        f"Benchmark result — {summary['status']}",
        f"{summary['evaluated']}/{summary['total']} points compared, {summary['passed']} passed, "
        f"{summary['failed']} failed, {summary['unsupported']} unsupported, {summary['unavailable']} unavailable",
        f"[{'PASS' if summary['coverage_passed'] else 'FAIL'}] At least one comparison and full coverage of supported points",
        f"[{'PASS' if summary['tolerance_passed'] else 'FAIL'}] Every compared point within ±{tolerance_pct:g}% of measured CP",
        'The tolerance is a configurable TMPE acceptance criterion.',
    ]
    if summary['evaluated']:
        worst = max((row for row in rows if row['absolute_error_pct'] is not None),
                    key=lambda row: row['absolute_error_pct'])
        report.append(f"Absolute percentage error averaged {summary['mean_absolute_error_pct']:.2f}%"
                      f" and reached {summary['max_absolute_error_pct']:.2f}% at run {worst['run']}, point {worst['point']}.")
    discrepancies = [f"{row['run']}/{row['point']}" for row in rows if row['operating_match_status'] == 'THRUST DIFFERS']
    if discrepancies:
        report.append('The original thrust coefficient differs from Table A-2 at run/point ' + ', '.join(discrepancies)
                      + '. TMPE used the original readings.')
    unavailable = Counter(row['reason'] for row in rows if row['comparison_status'] in ('UNSUPPORTED', 'UNAVAILABLE'))
    report.extend(f'{count} point(s) — {reason}' for reason, count in unavailable.items())
    return '\n'.join(report) + '\n'


def run_xv15_experimental(data_dir, output_dir, calculate_hover, *, tolerance_pct=DEFAULT_CP_TOLERANCE_PCT):
    measurements = read_experimental_data(data_dir / 'xv15_oarf_table_a2.csv', MEASUREMENT_FIELDS)
    operating_points = read_experimental_data(data_dir / 'xv15_oarf_tm86833_inputs.csv', OPERATING_FIELDS)
    rows = evaluate_xv15_experimental(measurements.values(), operating_points, calculate_hover,
                                      tolerance_pct=tolerance_pct)
    summary = summarize_xv15_experimental(rows, tolerance_pct)
    report = experimental_report(rows, tolerance_pct, summary)
    print(report, end='')

    output_root = output_dir.expanduser().resolve()
    output_root.mkdir(parents=True, exist_ok=True)
    run_dir = Path(mkdtemp(prefix='tmpe_experimental_', dir=output_root))
    tools_dir = Path(__file__).resolve().parent
    write_csv = runpy.run_path(str(tools_dir / 'tmpe_run_records.py'))['write_csv']
    write_csv(run_dir / 'points.csv', OUTPUT_FIELDS, rows)
    (run_dir / 'summary.txt').write_text(report, encoding='utf-8')
    print(f'Artifacts saved to {run_dir}')
    try:
        plot = runpy.run_path(str(tools_dir / 'tmpe_plots.py'))['plot_xv15_experimental']
    except ModuleNotFoundError as exc:
        if exc.name != 'matplotlib':
            raise
        print('Install Matplotlib in the current Python environment to generate the comparison graph.')
        return 1
    plot(run_dir / 'power_coefficient_comparison.png', rows, tolerance_pct)
    return int(summary['status'] != 'PASS')

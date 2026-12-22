"""Custom experimental validation and the legacy isolated-hover regression."""

from collections import Counter
import csv
import json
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


POWER_BASES = ('single_rotor_shaft', 'left_rotor_shaft', 'right_rotor_shaft', 'combined_rotor_shaft')
REFERENCE_NUMBERS = ('calibrated_airspeed_kt', 'shaft_power_hp')
TOOLS_DIR = Path(__file__).resolve().parent


def csv_records(path, *, required, allowed):
    """Yield rows with locations suitable for provenance and input errors."""
    path = Path(path).expanduser().resolve()
    with path.open(encoding='utf-8-sig', newline='') as stream:
        reader = csv.DictReader(stream, strict=True)
        try:
            header = reader.fieldnames or []
            absent = required.difference(header)
            unknown = set(header).difference(allowed)
            if len(header) != len(set(header)) or absent or unknown:
                raise ValueError(f'{path}: invalid header (missing: {", ".join(sorted(absent)) or "none"}; '
                                 f'unexpected: {", ".join(sorted(unknown)) or "none"}; column names must be unique)')
            for row in reader:
                location = f'{path}, line {reader.line_num}'
                if None in row:
                    raise ValueError(f'{location}: more values than columns')
                yield {key: (value or '').strip() for key, value in row.items()}, location
        except csv.Error as exc:
            raise ValueError(f'{path}, line {reader.line_num}: invalid CSV ({exc})') from exc


def read_number(raw, field, location):
    if not raw:
        return None
    try:
        number = float(raw)
    except ValueError as exc:
        raise ValueError(f'{location}: {field} requires a finite number') from exc
    if not math.isfinite(number):
        raise ValueError(f'{location}: {field} requires a finite number')
    return number


def read_validation_conditions(path, numeric_fields, model_choices):
    fields = ('model', *numeric_fields)
    allowed = {'test_id', 'source', *fields, *(f'{field}_source' for field in fields)}
    conditions = []
    ids = set()
    for row, location in csv_records(path, required={'test_id'}, allowed=allowed):
        test_id = row['test_id']
        if not test_id or test_id in ids:
            raise ValueError(f'{location}: test_id must be nonempty and unique')
        model = row.get('model')
        if model and model not in model_choices:
            raise ValueError(f'{location}: model must be one of {", ".join(model_choices)}')
        values = {field: read_number(row.get(field), field, location) for field in numeric_fields if row.get(field)}
        values['model'] = model or 'aircraft_trim'
        sources = {field: row.get(f'{field}_source') or row.get('source') or location for field in values}
        if not model:
            sources['model'] = 'TMPE default'
        conditions.append(dict(test_id=test_id, values=values, sources=sources, input_location=location))
        ids.add(test_id)
    if not conditions:
        raise ValueError(f'{path}: at least one operating condition is required')
    return conditions


def validation_reference_row(row, location):
    test_id, power_basis = row['test_id'], row['power_basis']
    if not test_id or power_basis not in POWER_BASES:
        raise ValueError(f'{location}: test_id and one of {", ".join(POWER_BASES)} are required')
    numbers = {field: read_number(row.get(field), field, location) for field in REFERENCE_NUMBERS}
    cas = numbers['calibrated_airspeed_kt']
    if cas is not None and cas < 0:
        raise ValueError(f'{location}: measured calibrated airspeed must be nonnegative')
    if all(value is None for value in numbers.values()):
        raise ValueError(f'{location}: supply a measured calibrated airspeed or measured shaft power')
    return dict(test_id=test_id, power_basis=power_basis, **numbers,
                source=row.get('source') or location, input_location=location)


def read_validation_references(path):
    required = {'test_id', 'power_basis'}
    references = {}
    keys = set()
    for row, location in csv_records(path, required=required, allowed={*required, *REFERENCE_NUMBERS, 'source'}):
        reference = validation_reference_row(row, location)
        key = (reference['test_id'], reference['power_basis'])
        if key in keys:
            raise ValueError(f'{location}: duplicate measurement for test_id {key[0]!r} and power basis {key[1]}')
        references.setdefault(key[0], []).append(reference)
        keys.add(key)
    return references


def save_validation_predictions(conditions, predictor, output_dir):
    """Calculate and persist every prediction using only operating inputs."""
    artifacts = runpy.run_path(str(TOOLS_DIR / 'tmpe_validation_artifacts.py'))
    run_dirs = {}
    for condition in conditions:
        prediction = predictor(dict(condition['values']))
        run_dirs[condition['test_id']] = artifacts['save_prediction'](output_dir, condition, prediction)
    return run_dirs


def existing_validation_runs(paths):
    run_dirs = {}
    for path in paths:
        path = Path(path).expanduser().resolve()
        with (path / 'prediction.json').open(encoding='utf-8') as stream:
            prediction = json.load(stream)
        test_id = prediction.get('test_id') if isinstance(prediction, dict) else None
        if not isinstance(test_id, str) or not test_id or test_id in run_dirs:
            raise ValueError(f'{path}: saved predictions must have unique test IDs')
        run_dirs[test_id] = path
    return run_dirs


def compare_validation_prediction(test_id, prediction, references, reference_error=''):
    measured_by_basis = {row['power_basis']: row for row in references}
    bases = [basis for basis in POWER_BASES
             if prediction['shaft_power_hp'].get(basis) is not None or basis in measured_by_basis]
    if not bases:
        bases = ['single_rotor_shaft' if prediction['power_model'] == 'isolated_hover' else 'combined_rotor_shaft']
    rows = []
    for basis in bases:
        measured = measured_by_basis.get(basis, {})
        predicted_hp, measured_hp = prediction['shaft_power_hp'].get(basis), measured.get('shaft_power_hp')
        predicted_cas = prediction['calibrated_airspeed_kt']
        measured_cas = measured.get('calibrated_airspeed_kt')
        row = dict(test_id=test_id, power_basis=basis, predicted_calibrated_airspeed_kt=predicted_cas,
                   predicted_shaft_power_hp=predicted_hp, reference_calibrated_airspeed_kt=measured_cas,
                   reference_shaft_power_hp=measured_hp, reference_source=measured.get('source'),
                   reference_input_location=measured.get('input_location'),
                   prediction_power_status=prediction['power_status'].get(basis),
                   prediction_cas_status=prediction['cas_status'])
        reasons = []
        for metric, predicted, reference in (('shaft_power', predicted_hp, measured_hp),
                                             ('airspeed', predicted_cas, measured_cas)):
            error = None
            label = metric.replace('_', ' ')
            if predicted is None:
                reasons.append(f'Calculated {label} unavailable for this comparison.')
            elif reference is None:
                reasons.append(f'Measured {label} unavailable for this comparison.')
            elif reference == 0:
                reasons.append(f'Percentage error undefined for zero measured {label}.')
            else:
                error = 100 * ((predicted - reference) / abs(reference))
                if not math.isfinite(error):
                    reasons.append(f'Percentage error outside the numeric range for {label}.')
                    error = None
            row[f'{metric}_signed_error_pct'] = error
            row[f'{metric}_absolute_error_pct'] = None if error is None else abs(error)
        status = ('COMPARED' if row['shaft_power_signed_error_pct'] is not None else
                  'PARTIAL' if row['airspeed_signed_error_pct'] is not None else 'UNAVAILABLE')
        rows.append(dict(row, status=status, reason=' '.join(reasons)))
    return dict(test_id=test_id, reference_status='ERROR' if reference_error else 'LOADED' if references else 'MISSING',
                reference_reason=reference_error or ('' if references else 'No reference measurements supplied for this test.'),
                rows=rows)


def finish_validation(run_dirs, reference_loader):
    """Load held-out measurements and compare only with persisted predictions."""
    artifacts = runpy.run_path(str(TOOLS_DIR / 'tmpe_validation_artifacts.py'))
    predictions = {}
    for test_id, run_dir in run_dirs.items():
        with (run_dir / 'prediction.json').open(encoding='utf-8') as stream:
            predictions[test_id] = json.load(stream)
    reference_error = ''
    try:
        references = reference_loader()
        unknown_ids = set(references).difference(run_dirs)
        if unknown_ids:
            raise ValueError(f'Reference file has test IDs without saved predictions: {", ".join(sorted(unknown_ids))}')
    except (OSError, ValueError) as exc:
        references = {}
        reference_error = str(exc)
    comparisons = {}
    for test_id, run_dir in run_dirs.items():
        comparison = compare_validation_prediction(test_id, predictions[test_id], references.get(test_id, ()), reference_error)
        artifacts['save_comparison'](run_dir, comparison)
        comparisons[test_id] = comparison
    return comparisons


def choose_numbered(prompt, options):
    for number, option in enumerate(options, 1):
        print(f'[{number}] {option}')
    while True:
        choice = input(f'{prompt} [1] ').strip() or '1'
        if choice in {str(number) for number in range(1, len(options) + 1)}:
            return int(choice) - 1
        print(f'Enter a number from 1 to {len(options)}.')


def ask_validation_number(prompt):
    while True:
        try:
            return read_number(input(f'{prompt} [blank if unknown] ').strip(), prompt, 'Interactive entry')
        except ValueError as exc:
            print(exc)


def enter_validation_condition(physics):
    models = physics['MODEL_CHOICES']
    test_id = input('Test ID [test-1] ').strip() or 'test-1'
    labels = {'aircraft_trim': 'Aircraft trim assessment (shaft power unavailable)',
              'isolated_hover': 'Isolated hover (single XV-15 rotor at prescribed thrust)',
              'resolved_rotor': 'Resolved rotor (A-32 power using supplied operating states)'}
    model = models[choose_numbered('Power model', [labels[model] for model in models])]
    print('Enter independent operating inputs. Leave unknown values blank.')
    values = {'model': model}
    numeric_fields = physics['MODEL_CONDITION_FIELDS'][model]
    if model == 'resolved_rotor':
        print('For each rotor, enter values in local wind-mast axes. Skip a side if its operating state is unknown.')
    for field in numeric_fields:
        if field in ('left_shaft_omega_rad_s', 'right_shaft_omega_rad_s'):
            side = field.partition('_')[0]
            print(f'Enter the {side} rotor state or leave its shaft speed blank to skip that side.')
        elif model == 'resolved_rotor' and field.startswith(('left_', 'right_')):
            side = field.partition('_')[0]
            if f'{side}_shaft_omega_rad_s' not in values:
                continue
        value = ask_validation_number(field)
        if value is not None:
            values[field] = value
    source = input('Operating input source [interactive entry] ').strip() or 'Interactive entry'
    return dict(test_id=test_id, values=values, sources=dict.fromkeys(values, source), input_location='Interactive entry')


def prompt_validation_references(run_dirs):
    options = ['Skip reference measurements', 'Import reference CSV']
    if len(run_dirs) == 1:
        options.append('Enter reference measurements for this test')
    while True:
        try:
            choice = choose_numbered('Reference measurements', options)
            if choice == 0:
                return {}
            if choice == 1:
                path = input('Reference CSV path ').strip()
                if path:
                    return read_validation_references(path)
                continue
            test_id, = run_dirs
            print('Use rotor shaft horsepower measured at the stated shaft basis.')
            power_basis = POWER_BASES[choose_numbered('Measured power basis', POWER_BASES)]
            measurements = {field: ask_validation_number(field) for field in REFERENCE_NUMBERS}
            location = 'Interactive reference entry'
            source = input('Measurement source [interactive entry] ').strip() or location
            row = dict(test_id=test_id, power_basis=power_basis, source=source,
                       **{field: '' if value is None else str(value) for field, value in measurements.items()})
            try:
                return {test_id: [validation_reference_row(row, location)]}
            except ValueError as exc:
                print(exc)
        except (EOFError, KeyboardInterrupt):
            print('\nReference entry skipped.')
            return {}


def run_custom_validation(args, physics, predictor, *, interactive):
    if args.validation_run:
        run_dirs = existing_validation_runs(args.validation_run)
    else:
        input_path = args.validation_inputs
        if not input_path and choose_numbered('Operating conditions', ['Enter one test', 'Import operating CSV']) == 1:
            path = input('Operating CSV path ').strip()
            if not path:
                raise ValueError('An operating CSV path is required.')
            input_path = Path(path)
        conditions = (read_validation_conditions(input_path, physics['NUMERIC_CONDITION_FIELDS'], physics['MODEL_CHOICES'])
                      if input_path else [enter_validation_condition(physics)])
        run_dirs = save_validation_predictions(conditions, predictor, args.output_dir)
        for test_id, run_dir in run_dirs.items():
            print(f'Prediction saved for {test_id} — {run_dir}', flush=True)

    def load_references():
        if args.validation_reference:
            return read_validation_references(args.validation_reference)
        return prompt_validation_references(run_dirs) if interactive else {}

    comparisons = finish_validation(run_dirs, load_references)
    for test_id, run_dir in run_dirs.items():
        print(f'Validation report for {test_id} — {run_dir / "summary.txt"}')
    if len(run_dirs) > 1:
        artifacts = runpy.run_path(str(TOOLS_DIR / 'tmpe_validation_artifacts.py'))
        batch_dir = artifacts['save_batch_comparison'](args.output_dir, run_dirs, comparisons)
        print(f'Batch reports saved — {batch_dir}')
    failure = next((result['reference_reason'] for result in comparisons.values() if result['reference_status'] == 'ERROR'), '')
    if failure:
        print(f'Reference measurements could not be loaded — {failure}')
    return int(bool(failure))

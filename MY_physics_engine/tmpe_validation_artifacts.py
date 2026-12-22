"""Persist the two experimental validation stages and visualize calculated results."""

from collections import defaultdict
from datetime import datetime, timezone
import json
from math import isfinite
from pathlib import Path
import runpy
from tempfile import TemporaryDirectory, mkdtemp


POWER_LABELS = {
    'single_rotor_shaft': 'Single isolated rotor',
    'left_rotor_shaft': 'Left rotor',
    'right_rotor_shaft': 'Right rotor',
    'combined_rotor_shaft': 'Both rotors combined',
}
ERROR_FIELDS = (
    'test_id', 'power_basis', 'status', 'reason',
    'predicted_calibrated_airspeed_kt', 'reference_calibrated_airspeed_kt',
    'predicted_shaft_power_hp', 'reference_shaft_power_hp', 'prediction_power_status',
    'prediction_cas_status', 'reference_source', 'reference_input_location',
    'shaft_power_signed_error_pct', 'shaft_power_absolute_error_pct',
    'airspeed_signed_error_pct', 'airspeed_absolute_error_pct',
)
COMPARISON_HEADING = '\nExperimental references · '
PREDICTED_COLOR = '#17678a'
MEASURED_COLOR = '#b74d19'
GRID_COLOR = '#dce3e9'
WRITE_CSV = runpy.run_path(str(Path(__file__).with_name('tmpe_run_records.py')))['write_csv']


def _new_directory(output_root, kind):
    output_root = Path(output_root).expanduser().resolve()
    output_root.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    return Path(mkdtemp(prefix=f'tmpe_validation_{kind}{timestamp}_', dir=output_root))


def _write_json(path, data):
    with path.open('x', encoding='utf-8') as stream:
        json.dump(data, stream, allow_nan=False, indent=2, sort_keys=True)
        stream.write('\n')


def _is_number(value):
    return isinstance(value, (float, int)) and isfinite(value)


def _figure(figsize):
    try:
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.figure import Figure
    except ModuleNotFoundError as exc:
        if exc.name != 'matplotlib':
            raise
        return None
    figure = Figure(figsize=figsize, layout='constrained')
    FigureCanvasAgg(figure)
    return figure


def _plot_calculated_states(path, states):
    by_unit = defaultdict(list)
    for name, state in states.items():
        value = state.get('value')
        if _is_number(value):
            by_unit[state.get('units', '')].append((name.replace('_', ' ').capitalize(), value))
    if not by_unit:
        return 'Calculated state visualization unavailable. No numeric model states were calculated.'

    heights = [1.2 + .33 * len(points) for points in by_unit.values()]
    figure = _figure((9.5, sum(heights) + .7))
    if figure is None:
        return 'Calculated state visualization unavailable. PNG rendering requires Matplotlib.'
    figure.suptitle('TMPE calculated operating state', fontsize=16, fontweight='bold')
    axes = figure.subplots(len(heights), 1, squeeze=False, height_ratios=heights)
    for axis, (unit, points) in zip(axes[:, 0], by_unit.items()):
        positions = list(range(len(points)))
        axis.scatter([value for _, value in points], positions, color=PREDICTED_COLOR, zorder=3)
        axis.set_yticks(positions, [f'{name}  ({value:.5g})' for name, value in points])
        axis.set_ylim(len(points) - .5, -.5)
        axis.set_xlabel(unit if unit and unit != '1' else 'Dimensionless')
        axis.grid(axis='x', color=GRID_COLOR)
    figure.savefig(path, dpi=150, facecolor='white')
    return f'Calculated state visualization saved to {path.name}.'


def _plot_power(path, rows):
    by_basis = defaultdict(list)
    for row in rows:
        if _is_number(row.get('predicted_calibrated_airspeed_kt')) and _is_number(row.get('predicted_shaft_power_hp')):
            by_basis[row['power_basis']].append(row)
    if not by_basis:
        return 'Comparison graph unavailable. No test has both calculated calibrated airspeed and rotor shaft power.'

    figure = _figure((8.6, 1 + 3.6 * len(by_basis)))
    if figure is None:
        return 'Comparison graph unavailable. PNG rendering requires Matplotlib.'
    figure.suptitle('Rotor shaft power vs. calibrated airspeed', fontsize=16, fontweight='bold')
    axes = figure.subplots(len(by_basis), 1, squeeze=False)
    for axis, (basis, cases) in zip(axes[:, 0], by_basis.items()):
        calculated = defaultdict(list)
        for row in cases:
            provisional = row.get('prediction_power_status') == 'PROVISIONAL'
            point = (row['predicted_calibrated_airspeed_kt'], row['predicted_shaft_power_hp'])
            calculated[provisional].append(point)
        for provisional, points in calculated.items():
            axis.scatter(*zip(*points), color=PREDICTED_COLOR, marker='D' if provisional else 'o', s=52,
                         label='TMPE calculation (provisional)' if provisional else 'TMPE calculation', zorder=3)
        measured = [(row['reference_calibrated_airspeed_kt'], row['reference_shaft_power_hp']) for row in cases
                    if _is_number(row.get('reference_calibrated_airspeed_kt'))
                    and _is_number(row.get('reference_shaft_power_hp'))]
        if measured:
            axis.scatter(*zip(*measured), color=MEASURED_COLOR, marker='x', s=75, linewidths=2,
                         label='Experimental measurement', zorder=4)
        if len(measured) < len(cases):
            axis.text(.02, .04, f'Complete experimental coordinates for {len(measured)}/{len(cases)} plotted tests',
                      transform=axis.transAxes, fontsize=9, color='#475569')
        axis.set_title(POWER_LABELS[basis], loc='left', fontsize=11, fontweight='bold')
        axis.set(xlabel='Calibrated airspeed (kt)', ylabel='Rotor shaft power (hp)')
        axis.legend(loc='best', frameon=False)
        axis.grid(color=GRID_COLOR)
        axis.set_axisbelow(True)
    figure.savefig(path, dpi=170, facecolor='white')
    return f'Power vs. calibrated airspeed graph saved to {path.name}.'


def save_prediction(output_root, condition, prediction):
    """Write a fresh test folder using only operating conditions and calculated results."""
    run_dir = _new_directory(output_root, '')
    _write_json(run_dir / 'inputs.json', condition)
    _write_json(run_dir / 'prediction.json', dict(prediction, test_id=condition['test_id']))
    _write_json(run_dir / 'blockers.json', {
        'test_id': condition['test_id'],
        'missing_variables': prediction['missing_variables'],
        'blockers': prediction['blockers'],
    })
    plot_status = _plot_calculated_states(run_dir / 'calculated_states.png', prediction['states'])
    with (run_dir / 'summary.txt').open('x', encoding='utf-8') as stream:
        stream.write(f"Custom Experimental Validation · {condition['test_id']!r}\n\n")
        stream.write(f"Operating model · {prediction['power_model']}\n")
        cas = prediction['calibrated_airspeed_kt']
        stream.write(f'Calibrated airspeed · {f"{cas:.4g} kt" if cas is not None else "unavailable"}\n')
        for basis, power in prediction['shaft_power_hp'].items():
            if power is not None:
                stream.write(f"{POWER_LABELS[basis]} · {power:.5g} shaft hp · {prediction['power_status'][basis]}\n")
        for note in dict.fromkeys([*prediction.get('model_notes', ()), *prediction['blockers'].values()]):
            stream.write(f'{note}\n')
        stream.write(f'{plot_status}\n')
    return run_dir


def save_comparison(run_dir, comparison):
    """Write or refresh reference artifacts without editing the saved prediction."""
    rows = [dict(row, test_id=comparison['test_id']) for row in comparison['rows']]
    summary = (run_dir / 'summary.txt').read_text(encoding='utf-8').partition(COMPARISON_HEADING)[0]
    with TemporaryDirectory(prefix='.comparison_', dir=run_dir) as temp:
        staged = Path(temp)
        _write_json(staged / 'comparison.json', comparison)
        WRITE_CSV(staged / 'percentage_errors.csv', ERROR_FIELDS, rows)
        graph = staged / 'power_vs_airspeed.png'
        plot_status = _plot_power(graph, rows)
        with (staged / 'summary.txt').open('x', encoding='utf-8') as stream:
            stream.write(f"{summary}{COMPARISON_HEADING}{comparison['reference_status']}\n")
            if comparison['reference_reason']:
                stream.write(f"{comparison['reference_reason']}\n")
            for row in rows:
                reason = f" · {row['reason']}" if row['reason'] else ''
                stream.write(f"{POWER_LABELS[row['power_basis']]} · {row['status']}{reason}\n")
            stream.write(f'{plot_status}\n')

        if graph.exists():
            graph.replace(run_dir / graph.name)
        else:
            (run_dir / graph.name).unlink(missing_ok=True)
        for name in ('percentage_errors.csv', 'summary.txt', 'comparison.json'):
            (staged / name).replace(run_dir / name)


def save_batch_comparison(output_root, run_dirs, comparisons):
    """Index the per-test artifacts and plot multiple operating points by rotor power basis."""
    batch_dir = _new_directory(output_root, 'batch_')
    WRITE_CSV(batch_dir / 'tests.csv', ('test_id', 'output_directory', 'reference_status'), [
        dict(test_id=test_id, output_directory=str(run_dir), reference_status=comparisons[test_id]['reference_status'])
        for test_id, run_dir in run_dirs.items()
    ])
    rows = [dict(row, test_id=test_id) for test_id in run_dirs for row in comparisons[test_id]['rows']]
    WRITE_CSV(batch_dir / 'percentage_errors.csv', ERROR_FIELDS, rows)
    plot_status = _plot_power(batch_dir / 'power_vs_airspeed.png', rows)
    (batch_dir / 'summary.txt').write_text(
        f'Custom Experimental Validation · {len(comparisons)} tests\n\n'
        f'Individual test folders listed in tests.csv.\n{plot_status}\n', encoding='utf-8',
    )
    return batch_dir

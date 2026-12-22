"""Optional PNG plots of the source tables and recorded TMPE run."""

from collections import defaultdict
from math import isfinite, nan
from pathlib import Path
from tempfile import NamedTemporaryFile

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D


MAST_COLORS = {0: '#17678a', 90: '#b74d19'}
MACH_STYLES = ('-', '--', ':', '-.', (0, (6, 2, 1, 2, 1, 2)))
RUNTIME_MARKERS = {'exact': 'D', 'interpolated': 'x'}
RUNTIME_LABELS = {'exact': 'Exact lookup in this run', 'interpolated': 'Interpolated in this run'}
PRIMARY_COLOR = '#17678a'
SECONDARY_COLOR = '#b74d19'
GRID_COLOR = '#dce3e9'


def plot_xv15_experimental(path, rows, tolerance_pct):
    """Save measured and calculated isolated-hover power and paired residuals."""
    figure = Figure(figsize=(9.0, 6.6), layout='constrained')
    FigureCanvasAgg(figure)
    power, residual = figure.subplots(2, 1, sharex=True, gridspec_kw={'height_ratios': (2, 1)})
    figure.suptitle('XV-15 isolated rotor hover', fontsize=16, fontweight='bold')
    power.set_title('NASA CR-2017-219486 Table A-2 · wind-corrected power', fontsize=11)
    compared = [row for row in rows if row['signed_error_pct'] is not None]
    for values, key_x, key_y, label, color, marker in (
        (compared, 'ct_measured', 'cp_measured', 'NASA measurement', PRIMARY_COLOR, 'o'),
        (compared, 'ct_input', 'cp_predicted', 'TMPE prediction', SECONDARY_COLOR, '+'),
        ([row for row in rows if row['signed_error_pct'] is None], 'ct_measured', 'cp_measured',
         'NASA measurement without comparison', '#64748b', 'x'),
    ):
        points = [(row[key_x], row[key_y]) for row in values if row[key_x] is not None and row[key_y] is not None]
        if points:
            x, y = zip(*points)
            power.scatter(x, y, label=label, c=color, marker=marker, s=25, alpha=.78)
    if power.collections:
        power.legend(loc='upper left', frameon=False)
    power.set_ylabel(r'Power coefficient $C_P$')

    residual.axhline(0, color='#475569', linewidth=.8)
    residual.axhspan(-tolerance_pct, tolerance_pct, color='#dcece5', label=f'±{tolerance_pct:g}% tolerance')
    for status, color in (('PASS', PRIMARY_COLOR), ('FAIL', '#a53c28')):
        points = [(row['ct_input'], row['signed_error_pct']) for row in compared if row['comparison_status'] == status]
        if points:
            x, y = zip(*points)
            residual.scatter(x, y, color=color, s=18, label='Within tolerance' if status == 'PASS' else 'Outside tolerance')
    if compared:
        extent = max(2, max(abs(row['signed_error_pct']) for row in compared))
        residual.set_ylim(-1.12 * extent, 1.12 * extent)
    else:
        residual.text(.5, .55, 'No power coefficients could be compared', transform=residual.transAxes,
                      ha='center', color='#475569')
    residual.set_ylabel('Signed error (%)')
    residual.set_xlabel(r'Thrust coefficient $C_T$')
    residual.legend(loc='upper right', frameon=False, fontsize=8)
    for axis in (power, residual):
        axis.grid(color=GRID_COLOR, linewidth=.7)
        axis.set_axisbelow(True)
    figure.savefig(path, dpi=170, facecolor='white')


def coefficient_figure(tables_by_coefficient, rows):
    """Show the source samples by flap pair, mast angle and Mach band."""
    tables = [table for coefficient_tables in tables_by_coefficient.values() for table in coefficient_tables]
    flap_pairs = sorted({table[3] for table in tables})
    mach_bands = sorted({table[4] for table in tables if any(v is not None for v in table[5].values())})
    styles = dict(zip(mach_bands, MACH_STYLES))
    figure = Figure(figsize=(4 * len(flap_pairs), 8.6))
    axes = figure.subplots(2, len(flap_pairs), sharex=True, sharey='row', squeeze=False)
    legend = {}
    figure.suptitle('XV-15 wing-pylon coefficients', fontsize=18, fontweight='bold', y=.97)
    figure.text(.5, .92, 'NASA CR-166536 · Appendix B · Dots mark source entries',
                ha='center', color='#475569')

    for row_index, (coefficient, source_tables) in enumerate(tables_by_coefficient.items()):
        for axis, flap_pair in zip(axes[row_index], flap_pairs):
            # Merge pages within each source series. Keep gaps wherever the CSV
            # contains an undefined or conflicting cell.
            series = defaultdict(lambda: defaultdict(set))
            for _, _, mast, flaps, band, values in source_tables:
                if flaps != flap_pair:
                    continue
                for alpha, value in values.items():
                    series[mast, band][alpha].add(value)
            for (mast, band), samples in sorted(series.items()):
                low, high = band
                angles = sorted({alpha for (other_mast, (other_low, other_high)), other_samples in series.items()
                                 if mast == other_mast and max(low, other_low) <= min(high, other_high)
                                 for alpha in other_samples})
                values = []
                for alpha in angles:
                    defined = samples.get(alpha, set()) - {None}
                    values.append(next(iter(defined)) if len(defined) == 1 else nan)
                if all(not isfinite(value) for value in values):
                    continue
                style = styles.get(band, '-')
                color = MAST_COLORS[mast]
                axis.plot(angles, values, color=color, linewidth=1.25,
                          marker='o', markersize=3.1, linestyle=style)
                mach = f'{low:g}' if low == high else f'{low:g}–{high:g}'
                legend[mast, band] = Line2D([], [], color=color, linestyle=style, marker='o', markersize=4,
                                          label=f'Mast {mast:g}° · Mach {mach}')

            for kind, marker in RUNTIME_MARKERS.items():
                points = {(row['wing_alpha_deg'], row[coefficient]) for row in rows
                          if row.get(f'{coefficient}_lookup_kind') == kind
                          and (row.get('flap_deg'), row.get('flaperon_deg')) == flap_pair
                          and row.get('wing_alpha_deg') is not None and row.get(coefficient) is not None}
                if points:
                    axis.plot(*zip(*sorted(points)), color='#151922', linestyle='none', marker=marker,
                              markerfacecolor='none', markersize=7.2, markeredgewidth=1.35, zorder=4)
                    legend[kind] = Line2D([], [], color='#151922', linestyle='none', marker=marker,
                                          markerfacecolor='none', label=RUNTIME_LABELS[kind])

            axis.grid(color=GRID_COLOR, linewidth=.65)
            if row_index == 0:
                flap, flaperon = flap_pair
                axis.set_title(f'Flap {flap:g}° · Flaperon {flaperon:g}°', fontsize=11)
            else:
                axis.set_xlabel('Wing angle of attack (°)')
        label = r'Lift coefficient $C_L$' if coefficient == 'cl' else r'Drag coefficient $C_D$'
        axes[row_index, 0].set_ylabel(label)

    source_handles = [legend[key] for key in sorted(key for key in legend if isinstance(key, tuple))]
    runtime_handles = [legend[key] for key in RUNTIME_MARKERS if key in legend]
    if not runtime_handles:
        figure.text(.5, .132, 'No NASA coefficient lookup returned a value in this run.',
                    ha='center', color='#475569', fontsize=10)
    figure.legend(handles=source_handles + runtime_handles, loc='lower center', ncol=4,
                  frameon=False, bbox_to_anchor=(.5, .018), fontsize=9.5)
    figure.subplots_adjust(left=.065, right=.985, bottom=.19, top=.86, wspace=.14, hspace=.19)
    return figure


def _legacy_history(takeoff, transition):
    """Read staged results supplied by older programmatic callers."""
    nacelle = takeoff['nacelle_angle_deg']
    phase1 = takeoff.get('animation_frames') or [
        dict(row, simulation_time_s=row['time_s'], left_nacelle_deg=nacelle, right_nacelle_deg=nacelle)
        for row in takeoff['history']
    ]
    conversion = transition.get('conversion') or {}
    conversion_rows = conversion.get('animation_frames') or [
        dict(checkpoint, simulation_time_s=takeoff['elapsed_s'] + checkpoint['conversion_time_s'])
        for checkpoint in conversion.get('checkpoints', ())
    ]
    return tuple(dict(row, phase=phase)
                 for phase, rows in zip(('Phase 1', 'Conversion', 'Phase 2'),
                                        (phase1, conversion_rows, transition['rows'])) for row in rows)


def _history_value(row, key):
    if key == 'net_up_n' and key not in row:
        return row.get('net_vertical_force_n', (row.get('balance') or {}).get('net_vertical_force_n'))
    return row.get(key)


def history_figure(takeoff=None, transition=None, *, trace=None):
    """Plot the captured samples separately by phase, leaving unavailable values blank."""
    frames = _legacy_history(takeoff, transition) if trace is None else trace['frames']
    phases = defaultdict(list)
    for frame in frames:
        phases[frame['phase']].append(frame)
    geographic = any(row.get('north_distance_m') is not None for row in frames)
    horizontal_velocity = ((('north_velocity_mps', 'North'), ('east_velocity_mps', 'East')) if geographic else
                           (('forward_velocity_mps', 'Forward'), ('lateral_velocity_mps', 'Right')))
    horizontal_position = ((('north_distance_m', 'North'), ('east_distance_m', 'East')) if geographic else
                           (('forward_distance_m', 'Forward'), ('lateral_distance_m', 'Right')))
    series_by_panel = (
        ('Height above ground (m)', 1, (('height_agl_m', 'Height'),)),
        ('Ground position components (m)', 1, horizontal_position),
        ('Ground velocity components (m/s)', 1, (*horizontal_velocity, ('vertical_velocity_mps', 'Up'))),
        ('Aircraft attitude (°)', 1,
         (('roll_attitude_deg', 'Roll'), ('pitch_attitude_deg', 'Pitch'), ('heading_deg', 'Heading'))),
        ('Nacelle angle (°)', 1, (('left_nacelle_deg', 'Left'), ('right_nacelle_deg', 'Right'))),
        ('Wing lift (kN)', 1000, (('lift_n', 'Lift'),)),
        ('Wing drag (kN)', 1000, (('drag_n', 'Drag'),)),
        ('Net vertical force, up positive (kN)', 1000, (('net_up_n', 'Net vertical force'),)),
    )
    figure = Figure(figsize=(12.4, 10.5), layout='constrained')
    axes = figure.subplots(4, 2, sharex=True)
    figure.suptitle('XV-15 run history', fontsize=18, fontweight='bold')
    duration = max((row['simulation_time_s'] for row in frames), default=0)
    time_span = duration or 1
    conversion_rows = phases['Conversion']
    integrated = bool(trace and trace.get('integrated'))

    for axis, (title, scale, series) in zip(axes.flat, series_by_panel):
        axis.set_title(title, loc='left', fontsize=11, fontweight='bold')
        axis.grid(color=GRID_COLOR, linewidth=.65)
        if conversion_rows:
            axis.axvspan(conversion_rows[0]['simulation_time_s'], conversion_rows[-1]['simulation_time_s'],
                         color='#e9edf2', zorder=0)
        has_values = False
        for index, (key, label) in enumerate(series):
            label_for_phase = label
            color = (PRIMARY_COLOR, SECONDARY_COLOR, '#46577e')[index]
            linestyle = ('-', '--', ':')[index]
            for phase_rows in phases.values():
                values = [_history_value(row, key) for row in phase_rows]
                if not any(value is not None and isfinite(value) for value in values):
                    continue
                axis.plot([row['simulation_time_s'] for row in phase_rows],
                          [value / scale if value is not None and isfinite(value) else nan for value in values],
                          color=color, linestyle=linestyle, linewidth=1.65,
                          marker='.', markersize=3.5, label=label_for_phase)
                label_for_phase = '_nolegend_'
                has_values = True
        if not has_values:
            axis.text(.5, .5, 'Unavailable in this run', transform=axis.transAxes,
                      color='#475569', ha='center', va='center')
            axis.set_yticks([])
        elif len(series) > 1:
            axis.legend(loc='best', frameon=False, fontsize=9)
        axis.set_xlim(-.025 * time_span, 1.025 * time_span)
    for axis in axes[-1]:
        axis.set_xlabel('Total elapsed time (s)')

    phase2 = phases['Phase 2']
    audit = phase2[0] if phase2 else (transition or {}).get('preflight_audit', {})
    mode = ('illustrative integrated model' if integrated else
            (audit.get('phase2_requested_mode') or 'staged flight').lower())
    status = (trace['transition_status'] if trace is not None else transition['status']).lower()
    notes = [f'Run {mode} · {status}']
    if conversion_rows:
        notes.append('Shaded region · integrated conversion with scheduled nacelles' if integrated else
                     'Shaded region · prescribed nacelle conversion')
    ground_elevation = next((row['ground_elevation_msl_m'] for row in frames
                             if row.get('ground_elevation_msl_m') is not None), None)
    if ground_elevation is not None:
        notes.append(f'Ground elevation {ground_elevation:g} m MSL')
    if trace and trace.get('wind_speed_mps') is not None and trace.get('wind_from_deg') is not None:
        notes.append(f"Wind from {trace['wind_from_deg'] % 360:g}° true at {trace['wind_speed_mps']:g} m/s")
    if any((row.get('ground_support_n') or 0) > 0 for row in phases['Phase 1']):
        notes.append('Phase 1 vertical force is shown before ground support.')
    figure.supxlabel('\n'.join(notes), fontsize=9.5, color='#475569')
    return figure


def save_png(figure, output_dir, prefix):
    FigureCanvasAgg(figure)
    stream = NamedTemporaryFile(mode='wb', dir=output_dir, prefix=prefix, suffix='.png', delete=False)
    path = Path(stream.name)
    try:
        with stream:
            figure.savefig(stream, format='png', dpi=170, facecolor='white')
    except Exception:
        path.unlink(missing_ok=True)
        raise
    return path


def write_plots(selection, output_dir, takeoff=None, transition=None, read_tables=None, *, trace=None):
    output_dir.mkdir(parents=True, exist_ok=True)
    if selection in ('coefficients', 'all'):
        tables = {coefficient: read_tables(coefficient) for coefficient in ('cl', 'cd')}
        samples = transition['rows'] if trace is None else trace['frames']
        yield save_png(coefficient_figure(tables, samples), output_dir, 'nasa_wing_coefficients_')
    if selection in ('history', 'all'):
        yield save_png(history_figure(takeoff, transition, trace=trace), output_dir, 'tmpe_flight_history_')

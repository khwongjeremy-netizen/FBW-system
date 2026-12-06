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


def history_figure(takeoff, transition):
    """Plot each recorded phase separately, leaving unavailable values blank."""
    nacelle = takeoff['nacelle_angle_deg']
    initial_balance = takeoff['history'][0] if takeoff['history'] else takeoff['balance']
    phase1 = [dict(simulation_time_s=0.0, height_agl_m=0.0, vertical_velocity_mps=0.0,
                   net_vertical_force_n=initial_balance.get('net_vertical_force_n'))]
    phase1.extend(dict(row, simulation_time_s=row['time_s']) for row in takeoff['history'])
    for row in phase1:
        row.update(forward_velocity_mps=0.0, left_nacelle_deg=nacelle, right_nacelle_deg=nacelle)

    conversion = transition.get('conversion') or {}
    phase1_end = takeoff['elapsed_s']
    conversion_end = phase1_end + conversion.get('elapsed_s', 0.0)
    conversion_rows = [
        dict(checkpoint, simulation_time_s=phase1_end + checkpoint['conversion_time_s'],
             height_agl_m=takeoff['motion']['height_agl_m'],
             vertical_velocity_mps=takeoff['motion']['vertical_velocity_mps'], forward_velocity_mps=0.0)
        for checkpoint in conversion.get('checkpoints', ())
    ]
    phase2 = transition['rows']
    phases = (phase1, conversion_rows, phase2)
    series_by_panel = (
        ('Height above ground (m)', 1, (('height_agl_m', 'Height'),)),
        ('Ground speed components (m/s)', 1,
         (('forward_velocity_mps', 'Forward'), ('vertical_velocity_mps', 'Up'))),
        ('Nacelle angle (°)', 1, (('left_nacelle_deg', 'Left'), ('right_nacelle_deg', 'Right'))),
        ('Wing lift (kN)', 1000, (('lift_n', 'Lift'),)),
        ('Wing drag (kN)', 1000, (('drag_n', 'Drag'),)),
        ('Net vertical force, up positive (kN)', 1000, (('net_up_n', 'Net vertical force'),)),
    )
    figure = Figure(figsize=(12.4, 9.1), layout='constrained')
    axes = figure.subplots(3, 2, sharex=True)
    figure.suptitle('XV-15 run history', fontsize=18, fontweight='bold')
    duration = max(conversion_end, phase2[-1]['simulation_time_s'] if phase2 else 0)

    for axis, (title, scale, series) in zip(axes.flat, series_by_panel):
        axis.set_title(title, loc='left', fontsize=11, fontweight='bold')
        axis.grid(color=GRID_COLOR, linewidth=.65)
        if conversion_rows:
            axis.axvspan(phase1_end, conversion_end, color='#e9edf2', zorder=0)
        has_values = False
        for index, (key, label) in enumerate(series):
            label_for_phase = label
            color = PRIMARY_COLOR if index == 0 else SECONDARY_COLOR
            linestyle = '-' if index == 0 else '--'
            for phase_index, phase_rows in enumerate(phases):
                phase_key = 'net_vertical_force_n' if key == 'net_up_n' and phase_index == 0 else key
                values = [row.get(phase_key) for row in phase_rows]
                if not any(value is not None for value in values):
                    continue
                axis.plot([row['simulation_time_s'] for row in phase_rows],
                          [nan if value is None else value / scale for value in values],
                          color=color, linestyle=linestyle, linewidth=1.65,
                          marker='.', markersize=3.5, label=label_for_phase,
                          drawstyle='steps-pre' if phase_key == 'net_vertical_force_n' else 'default')
                label_for_phase = '_nolegend_'
                has_values = True
        if not has_values:
            axis.text(.5, .5, 'Unavailable in this run', transform=axis.transAxes,
                      color='#475569', ha='center', va='center')
            axis.set_yticks([])
        elif len(series) > 1:
            axis.legend(loc='best', frameon=False, fontsize=9)
        axis.set_xlim(-.025 * max(duration, 1), 1.025 * max(duration, 1))
    for axis in axes[-1]:
        axis.set_xlabel('Total elapsed time (s)')

    audit = phase2[0] if phase2 else transition.get('preflight_audit', {})
    mode = {'PRESCRIBED KINEMATIC': 'prescribed kinematic',
            'ILLUSTRATIVE PLANAR FORCE DEMONSTRATION': 'illustrative planar demonstration',
            'STRICT PHYSICS': 'strict physics'}.get(audit.get('phase2_requested_mode'), 'forward flight')
    status = {'PRESCRIBED': 'completed', 'CALCULATED': 'completed',
              'GROUND CONTACT': 'ground contact', 'UNAVAILABLE': 'stopped early' if phase2 else 'blocked'}
    notes = [f"Phase 2 {mode} · {status.get(transition['status'], transition['status'].lower())}"]
    if conversion_rows:
        notes.insert(0, 'Shaded region · prescribed nacelle conversion')
    if any((row.get('ground_support_n') or 0) > 0 for row in phase1):
        notes.append('Phase 1 vertical force is shown before ground support is applied.')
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


def write_plots(selection, output_dir, takeoff, transition, read_tables):
    output_dir.mkdir(parents=True, exist_ok=True)
    if selection in ('coefficients', 'all'):
        tables = {coefficient: read_tables(coefficient) for coefficient in ('cl', 'cd')}
        yield save_png(coefficient_figure(tables, transition['rows']), output_dir, 'nasa_wing_coefficients_')
    if selection in ('history', 'all'):
        yield save_png(history_figure(takeoff, transition), output_dir, 'tmpe_flight_history_')

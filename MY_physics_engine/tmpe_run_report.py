"""Terminal review of scenario inputs, recorded states and diagnostic blockers."""

from collections import Counter
import math
from textwrap import wrap


PHASE_NAMES = {
    'Phase 1': 'Phase 1 · Helicopter takeoff',
    'Conversion': 'Transition · Nacelle conversion',
    'Phase 2': 'Phase 2 · Forward flight',
}
CHECKPOINT_FRACTIONS = {
    'Phase 1': (0, .5, 1),
    'Conversion': (0, .25, .5, .75, 1),
    'Phase 2': (0, .25, .5, .75, 1),
}
LOOKUP_LABELS = {
    'exact': 'exact',
    'interpolated': 'interp',
    'assumed Mach boundary': 'A-Mach',
    'assumed flat plate': 'A-plate',
}
ROTOR_SIDES = ('left', 'right')
HY_FALLBACK_INPUTS = (
    ('cs0', 'Blade harmonic CS0'), ('cs1', 'Blade harmonic CS1'), ('cs2', 'Blade harmonic CS2'),
    ('cc1', 'Blade harmonic CC1'), ('cc2', 'Blade harmonic CC2'),
    ('longitudinal_flap_rad', 'Longitudinal flapping'), ('lateral_flap_rad', 'Lateral flapping'),
    ('longitudinal_cyclic_mast_rad', 'Longitudinal mast cyclic'), ('lateral_cyclic_mast_rad', 'Lateral mast cyclic'),
    ('h_lambda_coefficient', 'H-bar inflow coefficient C₁R/L'),
    ('induced_inflow', 'Induced inflow ratio'), ('inflow_distribution', 'Inflow distribution factor'),
    ('lift_slope_per_rad', 'Blade lift slope'), ('profile_drag_factor', 'Blade drag factor'),
    ('coning_rad', 'Blade coning'),
)


def number(value, digits=2):
    if value is None or not math.isfinite(value):
        return '—'
    rounded = round(value, digits)
    return f'{rounded:.{digits}f}'.rstrip('0').rstrip('.') if rounded else '0'


def input_text(value):
    if isinstance(value, (list, tuple)):
        return ' / '.join(map(input_text, value))
    if isinstance(value, (int, float)):
        return f'{value:.12g}' if math.isfinite(value) else '—'
    return str(value) if value is not None else '—'


def print_note(label, text):
    if text:
        print('\n'.join(wrap(f'{label} — {text}', width=100, subsequent_indent='  ')))


def print_table(headings, values, *, left_aligned=False):
    widths = [max(map(len, column)) for column in zip(headings, *values)]
    for row in (headings, ['-' * width for width in widths], *values):
        cells = (value.ljust(width) if left_aligned else value.rjust(width)
                 for value, width in zip(row, widths))
        print('  '.join(cells).rstrip())


def phase_time_text(durations):
    parts = ' + '.join(input_text(durations[phase]) for phase in PHASE_NAMES)
    return f'{parts} = {input_text(math.fsum(durations.values()))} s'


def print_scenario(inputs, phase_durations):
    print('\nSCENARIO REVIEW — INPUTS')
    groups = {}
    for item in inputs:
        value = ' '.join(part for part in (input_text(item['value']), item.get('units')) if part)
        status, source = item.get('status', ''), item.get('source', '')
        if source.startswith(f'{status} '):
            status = ''
        details = ' · '.join(filter(None, (status, source, item.get('reason'))))
        group = groups.setdefault(item.get('group', 'Scenario'), [])
        cells = (wrap(item['parameter'], width=34), wrap(value, width=22), wrap(details, width=43))
        for line in range(max(map(len, cells))):
            group.append(tuple(cell[line] if line < len(cell) else '' for cell in cells))
    for group, values in groups.items():
        print(f'\n{group}')
        print_table(('Parameter', 'Value', 'Source and status'), values, left_aligned=True)
    print(f'\nPlanned time · Phase 1 + transition + Phase 2 — {phase_time_text(phase_durations)}')


def closest_checkpoints(rows, phase):
    elapsed = rows[-1]['phase_time_s']
    checkpoints = {}
    for fraction in CHECKPOINT_FRACTIONS[phase]:
        target = fraction * elapsed
        row = min(rows, key=lambda candidate: abs(candidate['phase_time_s'] - target))
        checkpoints[row['phase_time_s']] = row
    return tuple(checkpoints.values())


def table_number(key, scale=1, digits=2):
    def cell(row):
        value = row.get(key)
        return number(value * scale if value is not None else None, digits)
    return cell


LOCAL_TIME = ('t [s]', table_number('phase_time_s', digits=3))


def checkpoint_table(title, checkpoints, columns):
    columns = (LOCAL_TIME, *columns)
    print(f'\n{title}')
    print_table(tuple(label for label, _ in columns),
                [tuple(cell(row) for _, cell in columns) for row in checkpoints])


def report_checkpoints(checkpoints):
    checkpoint_table('Position and velocity (N = north, E = east, AGL = above the runway)', checkpoints, (
        ('Run [s]', table_number('simulation_time_s', digits=3)),
        ('N pos [m]', table_number('north_distance_m')), ('E pos [m]', table_number('east_distance_m')),
        ('AGL [m]', table_number('height_agl_m')), ('MSL [m]', table_number('altitude_msl_m')),
        ('N vel [m/s]', table_number('north_velocity_mps')),
        ('E vel [m/s]', table_number('east_velocity_mps')), ('Up [m/s]', table_number('vertical_velocity_mps')),
        ('Air [m/s]', table_number('airspeed_mps')),
    ))
    checkpoint_table('Attitude, body rates and nacelle angles', checkpoints, (
        ('Roll [°]', table_number('roll_attitude_deg')), ('Pitch [°]', table_number('pitch_attitude_deg')),
        ('Head [°]', table_number('heading_deg')),
        ('p [°/s]', table_number('body_p_rad_s', 180 / math.pi)),
        ('q [°/s]', table_number('body_q_rad_s', 180 / math.pi)),
        ('r [°/s]', table_number('body_r_rad_s', 180 / math.pi)),
        ('Nac L [°]', table_number('left_nacelle_deg')), ('Nac R [°]', table_number('right_nacelle_deg')),
    ))
    checkpoint_table('Rotor thrust T and signed mast-axis forces H/Y', checkpoints, tuple(
        (f'{component.upper()} {label} [kN]', table_number(f'{side}_rotor_{component}_n', .001, 3))
        for component in ('t', 'h', 'y') for side, label in (('left', 'L'), ('right', 'R'))))
    checkpoint_table('Wing aerodynamics', checkpoints, (
        ('Wing AoA [°]', table_number('wing_alpha_deg')), ('Mach', table_number('mach', digits=3)),
        ('CL', table_number('cl', digits=3)), ('CL src', lambda row: LOOKUP_LABELS.get(row.get('cl_lookup_kind'), '—')),
        ('CD', table_number('cd', digits=3)), ('CD src', lambda row: LOOKUP_LABELS.get(row.get('cd_lookup_kind'), '—')),
        ('Lift [kN]', table_number('lift_n', .001, 3)), ('Drag [kN]', table_number('drag_n', .001, 3)),
    ))
    force_columns = (
        ('Weight [kN]', table_number('aircraft_weight_n', .001, 3)),
        ('Net N [kN]', table_number('net_forward_n', .001, 3)),
        ('Net E [kN]', table_number('net_right_n', .001, 3)),
        ('Net up [kN]', table_number('net_up_n', .001, 3)),
        ('a N [m/s²]', table_number('forward_acceleration_mps2', digits=3)),
        ('a E [m/s²]', table_number('lateral_acceleration_mps2', digits=3)),
        ('a up [m/s²]', table_number('vertical_acceleration_mps2', digits=3)),
    )
    grounded = any(row.get('ground_support_n') for row in checkpoints)
    if grounded:
        force_columns += (('Support [kN]', table_number('ground_support_n', .001, 3)),)
    checkpoint_table('Weight, net forces and acceleration', checkpoints, force_columns)
    if grounded:
        print('Net force and acceleration show the balance before runway support. Supported states hold position.')


def report_rotor_status(rows):
    first = rows[0]
    print_note('Thrust', first.get('left_rotor_t_source') or 'UNAVAILABLE / missing modeled thrust source')
    components = tuple(f'{side}_rotor_{axis}' for side in ROTOR_SIDES for axis in ('h', 'y'))
    complete_count = sum(all(row.get(f'{key}_n') is not None for key in components) for row in rows)
    calculated = next(((row, key) for row in rows for key in components if row.get(f'{key}_n') is not None), None)
    if calculated:
        row, key = calculated
        source = row.get(f'{key}_source', '')
        status = f'{complete_count}/{len(rows)} states with all four components calculated using ASSUMED inputs.'
        print_note('Mast H/Y', f'{status} {source}')
    if complete_count < len(rows):
        reasons = {}
        for row in rows:
            for key in components:
                if row.get(f'{key}_n') is None:
                    reason = row.get(f'{key}_reason') or 'Required operating inputs unavailable'
                    reasons.setdefault(reason, row['simulation_time_s'])
        for reason, time in reasons.items():
            print_note('H/Y unavailable', f'{reason} (first occurrence at run time {number(time, 3)} s).')


def report_hy_assumptions(rows):
    fallbacks = []
    for field, label in HY_FALLBACK_INPUTS:
        by_side = []
        units = ''
        for side in ROTOR_SIDES:
            key = f'{side}_in_plane_{field}'
            chosen = [row for row in rows if row.get(f'{key}_source') == 'TMPE software-test assumption'
                      and row.get(key) is not None]
            values = dict.fromkeys(input_text(row[key]) for row in chosen)
            by_side.append(', '.join(values) or '—')
            if chosen:
                units = chosen[0].get(f'{key}_units', '')
        if any(value != '—' for value in by_side):
            fallbacks.append((label, *by_side, units))
    if fallbacks:
        print('\nMast H/Y inputs selected by the TMPE software-test fallback (ASSUMED)')
        print_table(('Input', 'Left', 'Right', 'Units'), fallbacks, left_aligned=True)


def report_wing_status(rows):
    for name in ('cl', 'cd'):
        kind_key = f'{name}_lookup_kind'
        counts = Counter(row.get(kind_key, 'unavailable') for row in rows)
        formatted = [f'{count} {kind}' for kind, count in sorted(counts.items())]
        sources = dict.fromkeys(source for row in rows if row.get(kind_key) in ('exact', 'interpolated')
                                for source in row.get(f'{name}_lookup_source', '').split(', ') if source)
        references = f'. NASA CR-166536 · {", ".join(sources)}' if sources else ''
        print_note(f'{name.upper()} evaluations', ', '.join(formatted) + references)
        fallback_rows = {}
        for row in rows:
            kind = row.get(kind_key, '')
            if kind.startswith('assumed'):
                fallback_rows.setdefault(kind, row)
        for gap in fallback_rows.values():
            reason = gap.get(f'{name}_lookup_reason') or 'Outside available coefficient coverage.'
            source = gap.get(f'{name}_lookup_source', '')
            time = number(gap['simulation_time_s'], 3)
            print_note(f'{name.upper()} fallback (first at run time {time} s)', f'{source}. {reason}')
    if any(row.get('wing_pylon_lookup_query') == 'NOT QUERIED' and row.get('q_pa') == 0 for row in rows):
        print('Wing lookup unavailable at zero chord-plane airflow. Dynamic pressure is zero in that plane.')
    blockers = dict.fromkeys(row['aero_reason'] for row in rows
                             if row.get('cl') is None and row.get('cd') is None and row.get('aero_reason'))
    for reason in blockers:
        print_note('Wing loads unavailable', reason)


def report_flight(trace, inputs):
    rows = trace['frames']
    final = rows[-1]
    strict = trace.get('physics_mode') == 'strict'
    print(f'\nFLIGHT RESULTS — {trace["transition_status"]}')
    print(f'Phase 1 + transition + Phase 2 — {phase_time_text(trace["phase_elapsed"])}')
    speed = final.get('spatial_airspeed_mps', final.get('airspeed_mps'))
    print(f'Final recorded state — {number(final["height_agl_m"], 1)} m AGL, '
          f'{number(final.get("altitude_msl_m"), 1)} m MSL, {number(speed, 1)} m/s airspeed')
    if strict:
        print_note('Trajectory', trace['animation_note'])
    if trace.get('transition_reason'):
        print_note('Run stopped', trace['transition_reason'])
    print('Checkpoint times are phase-local unless marked Run. A dash marks an unavailable value.')
    print('Wing lookup codes · exact/interp = NASA tables · A-Mach/A-plate = assumed fallback')
    for phase, title in PHASE_NAMES.items():
        phase_rows = [row for row in rows if row['phase'] == phase]
        print(f'\n{title}')
        if not phase_rows:
            print('Unavailable · run ended in an earlier phase.')
            continue
        elapsed = phase_rows[-1]['phase_time_s']
        planned = trace['phase_durations'][phase]
        print(f'Elapsed {number(elapsed, 3)} / {number(planned, 3)} s')
        report_checkpoints(closest_checkpoints(phase_rows, phase))
        if strict and phase != 'Phase 2':
            continue
        print()
        report_rotor_status(phase_rows)
        report_wing_status(phase_rows)

    print('\nMODEL SOURCES AND ASSUMPTIONS')
    print_note('Attitude model', final.get('attitude_response_source', ''))
    print_note('Loads and ground contact', final.get('excluded_loads', ''))
    assumptions = dict.fromkeys(
        assumption for row in rows for assumption in row.get('wing_assumptions', ())
        if assumption.startswith('ASSUMED'))
    for assumption in assumptions:
        print_note('Wing model', assumption)
    for item in inputs:
        if item.get('status') == 'ASSUMED' and item.get('reason'):
            print_note(item['parameter'], item['reason'])
    report_hy_assumptions(rows)

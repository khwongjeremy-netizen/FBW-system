"""Translate TMPE load and wind audits into side-view and rotor-inset graphics."""

from dataclasses import dataclass
import math
from textwrap import wrap


PANEL = '#101f29'
GRID = '#243741'
CYAN = '#62e5e0'
WHITE = '#eaf5f8'
MUTED = '#a7bbc6'
AMBER = '#ffc57c'
PRESCRIBED = '#aeb7ff'
SIDES = ('left', 'right')
WEIGHT_SOURCE = 'XML design gross mass'


@dataclass(frozen=True)
class ForceReadout:
    label: str
    value_n: float | None
    direction: tuple[float, float] | None
    status: str
    source: str = ''
    reason: str = ''
    anchor: str = 'center'


def finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def force_status(value, *details):
    if not finite(value):
        return 'unavailable'
    provenance = ' '.join(filter(None, details)).upper()
    if 'ASSUMED REFERENCE' in provenance:
        return 'assumed'
    if any(marker in provenance for marker in ('ILLUSTRATIVE', 'SOFTWARE FIXTURE', 'SOFTWARE-TEST')):
        return 'illustrative'
    if any(marker in provenance for marker in ('ASSUMED', 'PROVIDED', 'SUPPLIED INPUT')):
        return 'assumed'
    return 'prescribed' if 'PRESCRIBED' in provenance and 'CALCULATED' not in provenance else 'calculated'


def _readout(label, value, direction, *details, source='', reason='', anchor='center'):
    status = force_status(value, *details)
    if status == 'unavailable':
        return ForceReadout(label, None, None, status, source, reason or 'Load unavailable', anchor)
    if direction is None and value != 0:
        reason = reason or 'Side-view projection unavailable'
    return ForceReadout(label, value, direction, status, source, reason, anchor)


def _body_to_side(vector, level_to_body):
    if level_to_body is None or vector is None:
        return None
    # The audit supplies the engine's level-to-body rotation. Its transpose
    # maps an audited body load to level forward/right/down.
    level = []
    for axis in (0, 2):
        terms = [(row[axis], value) for row, value in zip(level_to_body, vector) if row[axis] != 0]
        if any(not finite(value) for _, value in terms):
            return None
        level.append(sum(coefficient * value for coefficient, value in terms))
    return level[0], -level[1]


def _side_components(vector, magnitude):
    if vector is None or not all(map(finite, vector)) or not finite(magnitude) or magnitude == 0:
        return None
    return vector[0] / magnitude, vector[1] / magnitude


def _phase1_thrust(frame, side):
    rotor = frame.get(side, {})
    value = rotor.get('value')
    vector = frame.get(f'{side}_thrust_body_n')
    rotation = frame.get('level_to_body')
    side_vector = (_body_to_side(vector, rotation) if rotation is not None
                   else None if vector is None else (vector[0], -vector[2]))
    status = rotor.get('source_status') or rotor.get('calibration_status') or rotor.get('status')
    model = frame.get('rotor_model')
    source = {'prototype-fixed-ct': 'Fixed CT / RPM', 'prototype-collective': 'Local collective CT'}.get(model)
    if frame.get('external_force_provider'):
        status, source = 'ASSUMED', 'External force input'
    return _readout(f'{side.title()} thrust', value, _side_components(side_vector, value), status,
                    rotor.get('ct_status'), source=source or rotor.get('source', ''),
                    reason=rotor.get('reason', '') if not finite(value) else '', anchor=side)


def _phase2_thrust(frame, side):
    prefix = f'{side}_rotor_'
    if frame.get('phase1_axial_projection_role') == 'ILLUSTRATIVE MOTION INPUT':
        value = frame.get(f'{side}_thrust_n')
        direction = _side_components((frame.get(prefix + 'forward_n'), frame.get(prefix + 'up_n')), value)
        return _readout(f'{side.title()} thrust', value, direction, 'ILLUSTRATIVE', source='Held Phase 1 axial thrust',
                        reason=frame.get(prefix + 'reason', '') if not finite(value) else '', anchor=side)
    value = frame.get(prefix + 't_n')
    vector = frame.get(f'{side}_thrust_body_n')
    if vector is None:
        vector = tuple(frame.get(prefix + f'body_{axis}_axial_contribution_n')
                       for axis in ('forward', 'right', 'down'))
    direction = _side_components(_body_to_side(vector, frame.get('level_to_body')), value)
    source = frame.get(prefix + 't_source') or ''
    status = frame.get(prefix + 't_status')
    if source.startswith('Held Phase 1 axial thrust'):
        source = 'Held Phase 1 axial thrust'
    elif source and not frame.get('integrated'):
        source = 'Rotor operating point'
    reason = '' if finite(value) else (frame.get(prefix + 't_reason') or frame.get('first_force_blocker') or '')
    return _readout(f'{side.title()} thrust', value, direction, status, source=source, reason=reason, anchor=side)


def _wing_readout(frame, load, coefficient):
    value = frame.get(f'{load}_n')
    kind = frame.get(f'{coefficient}_lookup_kind') or ''
    direction = None
    if finite(value):
        if frame.get('wing_force_basis') == 'body':
            vector = tuple(frame.get(f'wing_freestream_{load}_body_force_{axis}_n') for axis in 'xyz')
            direction = _side_components(_body_to_side(vector, frame.get('level_to_body')), value)
        elif kind == 'illustrative constant':
            direction = (0.0, 1.0) if load == 'lift' else (-1.0, 0.0)
        elif finite(frame.get('gamma_deg')):
            angle = math.radians(frame['gamma_deg'])
            sine, cosine = math.sin(angle), math.cos(angle)
            direction = (-sine, cosine) if load == 'lift' else (-cosine, -sine)
    lookup_status = frame.get('wing_pylon_lookup_status')
    aero_status = frame.get('aero_status')
    if frame.get('integrated'):
        source = frame.get(f'{coefficient}_lookup_source') or ''
        if kind in ('exact', 'interpolated'):
            source = f'NASA table · {kind}'
        elif kind.startswith('assumed '):
            source = kind.removeprefix('assumed ').capitalize()
        aero_status = lookup_status = kind
    elif kind == 'illustrative constant':
        source = f'Illustrative constant {coefficient.upper()}'
    elif kind.startswith('user table '):
        source = f'User table · {kind.removeprefix("user table ")}'
    elif kind and kind != 'unavailable':
        source = f'NASA table · {kind}'
    else:
        source = ''
    # A partial NASA lookup may have a calculated single load even if the
    # overall aero status is unavailable. Retain the selected lookup basis.
    reason = '' if finite(value) else (frame.get(f'{coefficient}_lookup_reason') or frame.get('aero_first_blocker')
                                       or frame.get('aero_reason') or frame.get('wing_freestream_reason') or '')
    return _readout(f'Wing {load}', value, direction, aero_status, lookup_status,
                    kind, source=source, reason=reason, anchor='wing')


def force_readouts(frame):
    """Return only the loads relevant to the current phase's side view."""
    if frame['phase'] == 'Conversion' and not frame.get('integrated'):
        return ()
    if frame['phase'] == 'Phase 1' and not frame.get('integrated'):
        left, right = (_phase1_thrust(frame, side) for side in SIDES)
        balance = frame.get('balance', {})
        net = balance.get('net_vertical_force_n')
        weight = _readout('Weight', balance.get('aircraft_weight_n'), (0.0, -1.0),
                          source=frame.get('weight_source') or WEIGHT_SOURCE,
                          reason=balance.get('reason', '') if balance.get('aircraft_weight_n') is None else '')
        net_status = 'ILLUSTRATIVE' if 'illustrative' in (left.status, right.status) else (
            'ASSUMED' if 'assumed' in (left.status, right.status) else balance.get('status'))
        net_load = _readout('Net vertical', net, (0.0, 1.0), net_status, source='Before ground support',
                            reason=balance.get('reason', '') if not finite(net) else '')
        return left, right, weight, net_load

    weight = _readout('Weight', frame.get('aircraft_weight_n'), (0.0, -1.0), frame.get('weight_status'),
                      source=frame.get('weight_source') or WEIGHT_SOURCE,
                      reason=frame.get('first_force_blocker', '') if frame.get('aircraft_weight_n') is None else '')
    return (*(_phase2_thrust(frame, side) for side in SIDES), weight,
            _wing_readout(frame, 'lift', 'cl'), _wing_readout(frame, 'drag', 'cd'))


def _rotor_in_plane(frame, side, axis):
    label = axis.upper()
    if frame['phase'] != 'Phase 2' and not frame.get('integrated'):
        if frame['phase'] == 'Phase 1':
            reason = 'Vertical-only force model'
        elif frame.get('conversion_status') == 'BLOCKED':
            reason = frame.get('conversion_reason') or 'Conversion blocked'
        else:
            reason = 'Nacelle schedule only'
        return _readout(label, None, None, reason=reason)
    prefix = f'{side}_rotor_{axis}'
    value = frame.get(prefix + '_n')
    source = frame.get(prefix + '_source') or ''
    status = frame.get(prefix + '_status')
    reason = frame.get(prefix + '_reason') or frame.get('first_force_blocker') or ''
    if frame.get('integrated') and status and ('ILLUSTRATIVE' in status or 'ASSUMED' in status):
        status, source = 'ASSUMED', 'CR-166536 equations · assumed inputs'
    elif source.startswith('NASA CR-166536'):
        source = 'NASA mast rotation'
    elif source and status == 'PROVIDED':
        source = 'Supplied load'
    return _readout(label, value, (1.0, 0.0), status, source=source, reason=reason)


def rotor_force_scale(frames):
    """Largest absolute H/Y magnitude in the run, with one scale for both sides."""
    return max((abs(value) for frame in frames if frame['phase'] == 'Phase 2' or frame.get('integrated')
                for side in SIDES for axis in 'hy'
                if finite(value := frame.get(f'{side}_rotor_{axis}_n'))), default=0.0)


def _panel(ax, width, height):
    ax.clear()
    ax.set_facecolor(PANEL)
    ax.set(xlim=(0, width), ylim=(0, height), xticks=[], yticks=[])
    for spine in ax.spines.values():
        spine.set_color(GRID)


def _screen_aspect(ax):
    """Multiplier for y offsets so x and y have the same displayed scale."""
    width = ax.get_xlim()[1] - ax.get_xlim()[0]
    height = ax.get_ylim()[1] - ax.get_ylim()[0]
    return ax.bbox.width * height / (ax.bbox.height * width)


def _arrow(ax, origin, delta, color, linestyle='solid', *, head_size=10):
    end = tuple(start + offset for start, offset in zip(origin, delta))
    ax.annotate('', xy=end, xytext=origin, arrowprops=dict(arrowstyle='-|>', color=color, linewidth=1.45,
                linestyle=linestyle, mutation_scale=head_size, shrinkA=0, shrinkB=0))


def _format_force(value):
    return f'{value:,.3g}' if abs(value) < 1000 else f'{value:,.0f}'


def _inset_readout(ax, x, y, load):
    if load.value_n is None:
        text, detail, color = f'{load.label} unavailable', load.reason, MUTED
    else:
        text = f'{load.label} {_format_force(load.value_n)} N · {load.status.upper()}'
        detail, color = load.source, AMBER if load.status in ('assumed', 'illustrative') else CYAN
    detail = wrap(detail, width=30, max_lines=2, placeholder='…')
    ax.text(x, y, text, color=color, size=8.1, va='top')
    ax.text(x, y - .24, '\n'.join(detail), color=MUTED, size=7.2, va='top', linespacing=1.11)


def _draw_mast(ax, frame, side, cx, h, y, force_scale_n):
    angle = frame.get(f'{side}_nacelle_deg')
    axes = frame.get(f'{side}_mast_force_axes_body')
    axes_available = axes is not None and all(axis is not None for axis in axes)
    t_axis = axes[2] if axes_available else frame.get(f'{side}_mast_axis_body')
    if t_axis is None:
        ax.text(cx, 2.62, 'Mast orientation\nunavailable', color=MUTED, size=8, ha='center', va='center')
    else:
        hub = cx, 2.73
        # The trace supplies directions for positive H, Y and T. The rotor
        # uses local (-H, Y, -T), so positive X_m and Z_m oppose H and T.
        # If only the nacelle orientation is available, the perpendicular
        # in-plane axis sketches the geometry without a load projection.
        h_axis = axes[0] if axes_available else (t_axis[2], 0, -t_axis[0])
        aspect = _screen_aspect(ax)
        h_side = h_axis[0], -h_axis[2] * aspect
        t_side = t_axis[0], -t_axis[2] * aspect
        nacelle = ((.12, -.07), (.15, -.47), (.09, -.66), (-.09, -.66), (-.15, -.47), (-.12, -.07))
        outline = [tuple(o + across * v + along * t for o, v, t in zip(hub, h_side, t_side))
                   for across, along in nacelle]
        ax.fill(*zip(*outline), edgecolor=WHITE, facecolor=PANEL, linewidth=.85)
        for basis, label in ((h_side, '+Xₘ'), (t_side, '+Zₘ')):
            dx, dy = -basis[0], -basis[1]
            ax.plot([cx - .93 * dx, cx + .83 * dx], [hub[1] - .93 * dy, hub[1] + .83 * dy],
                    color=MUTED, lw=.9, ls=':')
            ax.text(cx + 1.05 * dx, hub[1] + .98 * dy, label, color=MUTED, size=7.4, ha='center', va='center')
        dx, dy = h_side
        ax.plot([cx - .55 * dx, cx + .55 * dx], [hub[1] - .55 * dy, hub[1] + .55 * dy],
                color=WHITE, lw=1.45)
        ax.plot(*hub, marker='o', color=WHITE, markersize=4)
        if axes_available and force_scale_n and h.value_n:
            fraction = h.value_n / force_scale_n
            _load_arrow(ax, hub, h_side, fraction, h.status)
    ax.plot([cx - .9, cx + .9], [1.53, 1.53], color=MUTED, lw=.9, ls=':')
    ax.plot(cx, 1.53, marker='o', color=WHITE, markersize=3)
    if axes_available:
        # Both rails use body-right as the display direction.
        lateral_component = axes[1][1]
        sign = math.copysign(1.0, lateral_component)
        ax.text(cx + 1.06 * sign, 1.53, '+Yₘ', color=MUTED, size=7.4,
                ha='right' if sign < 0 else 'left', va='center')
        if force_scale_n and y.value_n:
            _load_arrow(ax, (cx, 1.53), (lateral_component, 0.0), y.value_n / force_scale_n, y.status)
    orientation = f'{angle:.1f}° nacelle' if finite(angle) else 'Nacelle angle unavailable'
    ax.text(cx, 3.91, f'{side.title()} rotor  /  {orientation}', color=WHITE, size=8.4, ha='center', va='center')


def _load_arrow(ax, origin, direction, fraction, status):
    assumed = status in ('assumed', 'illustrative')
    color = AMBER if assumed else PRESCRIBED if status == 'prescribed' else CYAN
    linestyle = 'dashed' if assumed else 'dotted' if status == 'prescribed' else 'solid'
    delta = tuple(.83 * fraction * component for component in direction)
    _arrow(ax, origin, delta, color, linestyle, head_size=min(9, 24 * math.hypot(*delta)))


def draw_rotor_inset(ax, frame, *, force_scale_n=None):
    """Draw side-specific mast axes and loads on a shared run-wide H/Y scale."""
    _panel(ax, 8, 5.0)
    ax.text(.25, 4.79, 'Rotor close-up', color=WHITE, size=11, weight='bold', va='top')
    ax.text(.25, 4.43, 'Positive H points along −Xₘ  ·  Positive Y along +Yₘ', color=MUTED, size=7.9, va='top')
    if force_scale_n is None:
        force_scale_n = rotor_force_scale((frame,))
    if force_scale_n:
        ax.plot([5.05, 5.88], [4.64, 4.64], color=MUTED, lw=.95)
        ax.text(6.02, 4.64, f'{_format_force(force_scale_n)} N', color=MUTED, size=7.6, va='center')
    ax.plot([4, 4], [.18, 4.18], color=GRID, lw=1)
    for side, cx in zip(SIDES, (2, 6)):
        h = _rotor_in_plane(frame, side, 'h')
        y = _rotor_in_plane(frame, side, 'y')
        _draw_mast(ax, frame, side, cx, h, y, force_scale_n)
        _inset_readout(ax, cx - 1.73, 1.27, h)
        _inset_readout(ax, cx - 1.73, .64, y)


def draw_wind(ax, wind_ned, speed, from_deg, phase, *, integrated=False, heading_deg=None):
    """Draw meteorological wind and the aircraft nose on a true-north compass."""
    _panel(ax, 8, 2.4)
    cx, cy, radius = 1.1, 1.11, .69
    aspect = _screen_aspect(ax)
    theta = [math.radians(step * 5) for step in range(73)]
    ax.plot([cx + radius * math.sin(t) for t in theta], [cy + radius * math.cos(t) * aspect for t in theta],
            color=GRID, lw=1)
    for label, dx, dy in (('N', 0, 1), ('E', 1, 0), ('S', 0, -1), ('W', -1, 0)):
        ax.text(cx + .91 * dx, cy + .9 * dy * aspect, label, color=MUTED, size=7.4, ha='center', va='center')
    ax.plot([cx - radius, cx + radius], [cy, cy], color=GRID, lw=.7)
    ax.plot([cx, cx], [cy - radius * aspect, cy + radius * aspect], color=GRID, lw=.7)
    title = 'Wind input unavailable'
    caption = ''
    if (wind_ned is not None and len(wind_ned) == 3 and all(map(finite, wind_ned))
            and finite(speed) and speed >= 0 and finite(from_deg)):
        title = f'Wind FROM {from_deg % 360:g}° true   ·   {speed:g} m/s'
        north, east, _ = wind_ned
        if speed > 0:
            dx, dy = radius * east / speed, radius * north / speed * aspect
            _arrow(ax, (cx - dx, cy - dy), (dx * 2, dy * 2), CYAN)
            caption = f'Airflow arrow  ·  N {north + 0.0:+.2f} / E {east + 0.0:+.2f} m/s'
        else:
            ax.plot(cx, cy, marker='o', color=CYAN, markersize=4)
            caption = 'Calm wind input'
    ax.text(2.35, 1.8, title, color=WHITE, size=9.4, weight='bold', va='top')
    if phase == 'Phase 1' and not integrated:
        caption = '\n'.join(filter(None, (caption, 'Vertical-only motion model')))
    elif phase == 'Conversion' and not integrated:
        caption = '\n'.join(filter(None, (caption, 'Nacelle schedule only')))
    if finite(heading_deg):
        heading = math.radians(heading_deg)
        _arrow(ax, (cx, cy), (.57 * radius * math.sin(heading), .57 * radius * math.cos(heading) * aspect),
               WHITE, 'dotted', head_size=8)
        caption = '\n'.join(filter(None, (caption, f'Nose marker  ·  Heading {heading_deg % 360:.1f}° true')))
    ax.text(2.35, 1.26, caption, color=MUTED, size=8.0, va='top', linespacing=1.32)

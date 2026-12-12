"""Display or export playback of recorded TMPE simulation states."""

from bisect import bisect_right
from dataclasses import asdict
import json
from math import cos, hypot, radians, sin
from os import environ
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile
from textwrap import shorten
from time import monotonic

from tmpe_animation_forces import (
    AMBER, CYAN, GRID, MUTED, PANEL, PRESCRIBED, WHITE,
    _rotor_in_plane, draw_rotor_inset, draw_wind, finite, force_readouts, rotor_force_scale,
)


BG = '#09131c'
PHASES = ('Phase 1', 'Conversion', 'Phase 2')
PHASE_LABELS = ('Phase 1 · Helicopter mode', 'Transition · Nacelle conversion', 'Phase 2 · Forward flight')
STYLES = {
    'calculated': (CYAN, '-'),
    'illustrative': (AMBER, '--'),
    'assumed': (AMBER, '--'),
    'prescribed': (PRESCRIBED, ':'),
    'unavailable': (MUTED, '-'),
}
BOUNDARY_HOLD_S = .65
DEFAULT_PLAYBACK_SPEED = .5
PLAYBACK_SPEEDS = (.25, .5, .75, 1, 1.5, 2, 3, 4)
SCENE_RECT = (.081, .374, .555, .475)
FIGURE_SIZE = (14.0, 8.4)
DEFAULT_EXPORT_PATH = Path(__file__).resolve().parents[1] / 'output' / 'tmpe-flight.gif'


class PlaybackTimeline:
    """Map the viewing clock to exact samples, with a pause at each phase boundary."""

    def __init__(self, frames):
        self.frames = tuple(frames)
        if not self.frames:
            raise ValueError('The run has no recorded states.')
        offsets = [0.0]
        self.phase_ranges = {}
        for previous, current in zip(self.frames, self.frames[1:]):
            delta = max(0.0, current['simulation_time_s'] - previous['simulation_time_s'])
            if current['phase'] != previous['phase']:
                delta += BOUNDARY_HOLD_S
            offsets.append(offsets[-1] + delta)
        for index, frame in enumerate(self.frames):
            first, _ = self.phase_ranges.get(frame['phase'], (index, index))
            self.phase_ranges[frame['phase']] = (first, index)
        self.offsets = tuple(offsets)
        self.duration = offsets[-1] + BOUNDARY_HOLD_S

    def index_at(self, playback_time_s):
        return max(0, bisect_right(self.offsets, playback_time_s) - 1)


def quantity(value, unit, digits=1):
    if not finite(value):
        return 'unavailable'
    magnitude = f'{value:,.{digits}f}'
    if abs(value) >= 1e5 or (value and round(value, digits) == 0):
        magnitude = f'{value:.3g}'
    return f'{magnitude}{unit}'


def compact(text, width):
    return shorten(' '.join(str(text or '').split()), width=width, placeholder='…')


def trajectory_style(frame):
    if frame.get('integrated'):
        return 'assumed' if 'ASSUMED' in (frame.get('trajectory_status') or '') else 'calculated'
    if frame['phase'] == 'Conversion':
        return 'unavailable' if frame.get('conversion_status') == 'BLOCKED' else 'prescribed'
    if frame['phase'] == 'Phase 1':
        motion = frame.get('motion', {})
        if not motion.get('advanced') and motion.get('status') != 'CALCULATED':
            return 'unavailable'
        if 'ILLUSTRATIVE' in (frame.get('trajectory_status') or ''):
            return 'illustrative'
        return 'calculated'
    if frame.get('audit_record') == 'PREFLIGHT ONLY':
        return 'unavailable'
    mode = frame.get('phase2_motion_mode') or frame.get('phase2_requested_mode') or ''
    if 'PRESCRIBED' in mode:
        return 'prescribed'
    if 'DEMONSTRATION' in mode:
        return 'illustrative'
    if 'CALCULATED' in frame.get('trajectory_status', ''):
        return 'calculated'
    return 'unavailable'


def phase_status(frame, trace, final):
    if trace.get('integrated'):
        if final and trace.get('transition_status') in ('GROUND CONTACT', 'UNAVAILABLE', 'STOPPED'):
            return f"{trace['transition_status'].capitalize()} · Illustrative model", 'unavailable'
        model = trajectory_style(frame)
        return 'Illustrative integrated motion' + (' · ASSUMED inputs' if model == 'assumed' else ''), model
    requested = trace.get('phase_durations', {}).get(frame['phase'])
    if frame['phase'] == 'Phase 1':
        if requested == 0:
            return 'Initial state · Zero duration', 'unavailable'
        model = trajectory_style(frame)
        if model == 'unavailable':
            return 'Motion unavailable · Start state retained', 'unavailable'
        if model == 'illustrative':
            return 'Illustrative vertical force balance', model
        return 'Vertical-only force balance', 'calculated'
    if frame['phase'] == 'Conversion':
        if frame.get('conversion_status') == 'BLOCKED':
            return 'Conversion blocked', 'unavailable'
        if requested == 0:
            return 'Zero duration · Prescribed target angles', 'prescribed'
        return 'Prescribed nacelle angles · Position and velocity held', 'prescribed'
    mode = frame.get('phase2_requested_mode') or ''
    if 'PRESCRIBED' in mode:
        label, style = 'Prescribed motion', 'prescribed'
    elif 'DEMONSTRATION' in mode:
        label, style = 'Illustrative planar force demonstration', 'illustrative'
    else:
        label, style = 'Strict physics', trajectory_style(frame)
    if final and trace.get('transition_status') in ('UNAVAILABLE', 'BLOCKED', 'STOPPED'):
        action = 'Stopped' if frame.get('phase2_time_s') else 'Blocked'
        return f'{action} · {label}', 'unavailable'
    if requested == 0:
        return f'Zero duration · {label}', style
    if mode == 'PRESCRIBED KINEMATIC':
        return f'{label} · Forces are diagnostic', style
    return label, style


def status_detail(frame, trace, final):
    if trace.get('integrated'):
        if final and trace.get('transition_reason'):
            return trace['transition_reason']
        return trace.get('animation_note') or ''
    if frame['phase'] == 'Phase 1':
        motion = frame.get('motion', {})
        if motion.get('status') in ('UNAVAILABLE', 'UNSUPPORTED'):
            return frame.get('balance', {}).get('reason') or motion.get('reason', '')
        return frame.get('excluded_loads') or 'Vertical-only motion. No integrated attitude response.'
    if frame['phase'] == 'Conversion':
        return frame.get('conversion_reason') or 'Rotor and wing loads are unavailable during conversion. The engine evaluates the angle schedule.'
    if final and trace.get('transition_status') == 'GROUND CONTACT':
        return trace.get('transition_reason', '')
    reasons = (frame.get('first_force_blocker'), frame.get('first_physics_blocker'),
               frame.get('force_balance_reason'), frame.get('aero_reason'),
               trace.get('transition_reason') if final else '')
    return next((reason for reason in reasons if reason), '')


def geographic_view(trace):
    """Legacy staged traces retain heading-aligned side-view coordinates."""
    return trace.get('integrated', False) or (
        any(finite(frame.get('north_distance_m')) for frame in trace['frames'])
        and not any(finite(frame.get('forward_distance_m')) for frame in trace['frames'])
    )


def position_components(frame, geographic=False):
    if geographic:
        horizontal = ('north_distance_m', 'east_distance_m')
    else:
        horizontal = ('forward_distance_m', 'lateral_distance_m')
    values = tuple(frame.get(key) for key in (*horizontal, 'height_agl_m'))
    # Integrated legacy frames recorded N/E under the old names as well.
    if geographic and frame.get('integrated') and not any(key in frame for key in horizontal):
        return position_components(frame)
    return tuple(value if finite(value) else None for value in values)


def velocity_components(frame, geographic=False):
    if geographic:
        horizontal = ('north_velocity_mps', 'east_velocity_mps')
    else:
        horizontal = ('forward_velocity_mps', 'lateral_velocity_mps')
    if geographic and frame.get('integrated') and not any(key in frame for key in horizontal):
        return velocity_components(frame)
    values = (frame.get(key) for key in (*horizontal, 'vertical_velocity_mps'))
    return tuple(value if finite(value) else None for value in values)


def phase_timing(trace, timeline, phase):
    duration = trace.get('phase_elapsed', {}).get(phase)
    bounds = timeline.phase_ranges.get(phase)
    if duration is None and bounds is not None:
        first, last = bounds
        duration = timeline.frames[last]['simulation_time_s'] - timeline.frames[first]['simulation_time_s']
    requested = trace.get('phase_durations', {}).get(phase)
    if bounds is None:
        return 'Skipped' if requested is None else f'Skipped ({requested:g} s requested)'
    if requested is not None and duration + 1e-8 < requested:
        return f'{duration:g} of {requested:g} s'
    return f'{duration:g} s'


def force_tag(label):
    return {
        'Left thrust': 'T L', 'Right thrust': 'T R', 'Weight': 'W',
        'Net vertical': 'Net', 'Wing lift': 'Lift', 'Wing drag': 'Drag',
    }.get(label, label)


def body_point(position, scale, pitch, point):
    x, y = point
    return (position[0] + scale * (x * cos(pitch) - y * sin(pitch)),
            position[1] + scale * (x * sin(pitch) + y * cos(pitch)))


def nacelle_roots(position, scale, pitch):
    # A small schematic stagger exposes both nacelles in the side view.
    return {side: body_point(position, scale, pitch, (x, .38))
            for side, x in (('left', -.62), ('right', .48))}


def draw_aircraft(ax, frame, position, scale, pitch):
    """Draw the airframe schematic and its current nacelle angles."""
    artists = []

    def outline(points, *, origin=position, angle=pitch, color=WHITE, width=1.5, style='-', zorder=5):
        line = [body_point(origin, scale, angle, point) for point in points]
        artists.extend(ax.plot(*zip(*line), color=color, lw=width, ls=style, zorder=zorder,
                               solid_capstyle='round', solid_joinstyle='round'))

    outline(((-2.28, -.08), (-2.22, .14), (-1.40, .18), (-.64, .25),
             (-.34, .43), (1.10, .43), (1.63, .30), (2.12, .12), (2.24, -.02),
             (2.07, -.18), (.79, -.29), (-.74, -.25), (-2.28, -.08)))
    outline(((-2.13, .14), (-2.30, .88), (-1.93, .88), (-1.39, .19)))
    outline(((-2.43, .22), (-1.33, .22)), width=1.0)
    outline(((1.03, .36), (1.51, .26), (1.83, .13), (1.06, .13), (1.03, .36)), color=MUTED, width=.9)
    outline(((-.95, .27), (.13, .31), (.72, .24)), color=MUTED, width=.9)
    outline(((-1.49, -.18), (-1.62, -.46), (-1.82, -.46)), width=1.0)
    outline(((.83, -.26), (.69, -.46), (.45, -.46)), width=1.0)
    for side, root in nacelle_roots(position, scale, pitch).items():
        angle = frame.get(f'{side}_nacelle_deg')
        if angle is None:
            continue
        axis = pitch + radians(angle)
        color = MUTED if side == 'left' else WHITE
        outline(((-.21, -.10), (.30, -.10), (.53, 0), (.30, .10),
                 (-.21, .10), (-.21, -.10)), origin=root, angle=axis, color=color, width=1.15)
        outline(((.53, -.43), (.53, .43)), origin=root, angle=axis, color=color, width=1.15)
    return artists


class AnimationView:
    def __init__(self, figure, trace):
        self.figure = figure
        self.trace = trace
        self.timeline = PlaybackTimeline(trace['frames'])
        self.frames = self.timeline.frames
        self.geographic = geographic_view(trace)
        self.forces = [force_readouts(frame) for frame in self.frames]
        self.inset_scale = rotor_force_scale(self.frames)
        self.current_index = None
        self.wind_state = None
        self.scene_artists = []
        self.force_text = []
        self.trails = []

        figure.set_facecolor(BG)
        figure.text(.052, .948, 'XV-15 flight visualization', color=WHITE, fontsize=22,
                    fontweight='bold', va='center')
        figure.text(.052, .909, 'TMPE  /  EDUCATIONAL SIMULATION', color=CYAN, fontsize=9, va='center')
        self.phase_text = figure.text(.966, .95, '', color=WHITE, ha='right', va='center', fontsize=14,
                                      fontweight='bold')
        self.clock_text = figure.text(.966, .912, '', color=CYAN, ha='right', va='center', fontsize=10)

        self.scene = figure.add_axes(SCENE_RECT, facecolor=PANEL)
        self.wind = figure.add_axes((.674, .733, .292, .164), facecolor=PANEL)
        self.rotor = figure.add_axes((.674, .351, .292, .367), facecolor=PANEL)
        self.timeline_ax = figure.add_axes((.052, .103, .914, .061), facecolor=BG)
        self.setup_scene()
        self.setup_timeline()

        figure.text(.052, .318, 'FLIGHT STATE', color=CYAN, fontsize=9, fontweight='bold')
        self.state_text = figure.text(.052, .299, '', color=WHITE, fontsize=9, va='top', linespacing=1.45)
        figure.text(.438, .318, 'FORCE READOUT', color=CYAN, fontsize=9, fontweight='bold')
        self.detail_text = figure.text(.052, .186, '', color=MUTED, fontsize=9, va='center')
        self.render_at(0.0)

    def setup_scene(self):
        from matplotlib.lines import Line2D

        ax = self.scene
        positions = [(x, z) for x, _, z in (position_components(row, self.geographic) for row in self.frames)]
        valid = [(x, y) for x, y in positions if x is not None and y is not None]
        if not valid:
            valid = [(0.0, 0.0)]
        xs, ys = zip(*valid)
        aspect = FIGURE_SIZE[0] * SCENE_RECT[2] / (FIGURE_SIZE[1] * SCENE_RECT[3])
        vertical_span = max(12.0, max(ys) - min(ys))
        horizontal_span = (max(xs) - min(xs)) / aspect
        self.track_position = self.trace.get('integrated') and horizontal_span > 2 * vertical_span
        self.span = (vertical_span if self.track_position else max(vertical_span, horizontal_span)) / .51
        self.half_width = self.span * aspect / 2
        x_mid = (max(xs) + min(xs)) / 2
        y_mid = (max(ys) + min(ys)) / 2
        if self.track_position:
            x_mid = xs[0]
        axis_name = 'North position (m)' if self.geographic else 'Position along heading (m)'
        ax.set(xlim=(x_mid - self.half_width, x_mid + self.half_width),
               ylim=(y_mid - self.span / 2, y_mid + self.span / 2),
               xlabel=axis_name, ylabel='Height above ground (m)')
        ax.set_aspect('equal', adjustable='box')
        ax.set_axisbelow(True)
        ax.grid(color=GRID, lw=.55)
        if ax.get_ylim()[0] <= 0:
            ax.axhspan(y_mid - self.span / 2, 0, facecolor=BG, alpha=.63, zorder=.5)
            ax.axhline(0, color=MUTED, lw=1.25, alpha=.8)
        ax.tick_params(colors=MUTED, labelsize=8, length=3)
        for axis in (ax.xaxis, ax.yaxis):
            axis.label.set(color=MUTED, fontsize=9)
        for spine in ax.spines.values():
            spine.set_color(GRID)
        ax.text(.014, .955, 'SIDE VIEW  /  SCHEMATIC AIRFRAME', transform=ax.transAxes, color=CYAN,
                fontsize=8, va='top', fontweight='bold', zorder=12)
        if ax.get_ylim()[0] <= 0:
            ax.text(.983, (0 - ax.get_ylim()[0]) / self.span + .012, 'GROUND', transform=ax.transAxes,
                    color=MUTED, fontsize=8, ha='right', va='bottom', zorder=12)

        peak = max((abs(force.value_n) for group in self.forces for force in group
                    if force.value_n is not None and force.direction is not None), default=0)
        self.force_scale = self.span * .145 / peak if peak else 0
        if peak:
            # The bars measure lengths in the side view. Off-plane components shorten arrows.
            unit_length = .145 / aspect
            ax.plot((.978 - unit_length, .978), (.088, .088), transform=ax.transAxes,
                    color=CYAN, lw=1.25, zorder=12)
            ax.text(.978, .05, f'Main force scale · {quantity(peak / 1000, " kN")}',
                    transform=ax.transAxes, ha='right', color=MUTED, fontsize=8, zorder=12)
        self.attitude_note = ax.text(.016, .032, '', transform=ax.transAxes, color=MUTED,
                                     fontsize=8, va='bottom', zorder=12)

        for first, last in self.timeline.phase_ranges.values():
            phase_positions = tuple(positions[index] if trajectory_style(self.frames[index]) != 'unavailable'
                                    else (None, None) for index in range(first, last + 1))
            style = trajectory_style(self.frames[last])
            if style == 'unavailable':
                style = next((trajectory_style(frame) for frame in reversed(self.frames[first:last])
                              if trajectory_style(frame) != 'unavailable'), 'unavailable')
            color, linestyle = STYLES[style]
            line, = ax.plot([], [], color=color, ls=linestyle, lw=1.3, alpha=.85, zorder=2)
            self.trails.append((first, phase_positions, line))

        legend = [
            Line2D([], [], color=CYAN, lw=1.4, label='Calculated'),
            Line2D([], [], color=AMBER, ls='--', lw=1.4, label='Illustrative / assumed'),
            Line2D([], [], color=PRESCRIBED, ls=':', lw=1.5, label='Prescribed'),
            Line2D([], [], color=MUTED, lw=0, label='Unavailable / not modeled'),
        ]
        ax.legend(handles=legend, loc='upper left', bbox_to_anchor=(.007, .925), ncols=2,
                  labelcolor=MUTED, facecolor=PANEL, edgecolor=GRID, fontsize=8, framealpha=.93)

    def setup_timeline(self):
        from matplotlib.patches import Rectangle

        ax = self.timeline_ax
        ax.set(xlim=(0, 3), ylim=(0, 1))
        ax.axis('off')
        self.progress = []
        for index, (phase, label) in enumerate(zip(PHASES, PHASE_LABELS)):
            bounds = self.timeline.phase_ranges.get(phase)
            info = phase_timing(self.trace, self.timeline, phase)
            color = CYAN if phase != 'Conversion' or self.trace.get('integrated') else PRESCRIBED
            ax.add_patch(Rectangle((index, .10), .965, .13, facecolor=GRID, edgecolor='none'))
            progress = Rectangle((index, .10), 0, .13, facecolor=color, edgecolor='none')
            ax.add_patch(progress)
            self.progress.append(progress)
            ax.text(index + .012, .58, label, fontsize=9, fontweight='bold',
                    color=WHITE if bounds is not None else MUTED, va='center')
            ax.text(index + .943, .58, info, fontsize=8, color=MUTED, ha='right', va='center')
        self.cursor = ax.axvline(0, ymin=.022, ymax=.31, color=WHITE, lw=1.25)

    def render_at(self, playback_time):
        index = self.timeline.index_at(playback_time)
        frame = self.frames[index]
        phase_index = PHASES.index(frame['phase'])
        for i, phase in enumerate(PHASES):
            bounds = self.timeline.phase_ranges.get(phase)
            width = 0
            if bounds is not None:
                first, last = bounds
                if i < phase_index:
                    width = .965
                elif i == phase_index:
                    start, end = self.timeline.offsets[first], self.timeline.offsets[last]
                    span = end - start or BOUNDARY_HOLD_S
                    width = .965 * min(1, max(0, (playback_time - start) / span))
            self.progress[i].set_width(width)
        self.cursor.set_xdata([phase_index + self.progress[phase_index].get_width()] * 2)
        if index != self.current_index:
            self.current_index = index
            self.draw_frame(index, frame)

    def draw_frame(self, index, frame):
        phase = frame['phase']
        final = index == len(self.frames) - 1
        self.phase_text.set_text(PHASE_LABELS[PHASES.index(phase)])
        status, state_style = phase_status(frame, self.trace, final)
        self.clock_text.set_text(f'{frame["simulation_time_s"]:.2f} s simulated  /  {status}')
        self.clock_text.set_color(STYLES[state_style][0])
        self.detail_text.set_text(compact(status_detail(frame, self.trace, final), 157))
        self.draw_state(frame)
        self.draw_scene(index, frame)
        self.draw_force_readout(self.forces[index])
        draw_rotor_inset(self.rotor, frame, force_scale_n=self.inset_scale)
        wind_state = (phase, frame.get('heading_deg'))
        if wind_state != self.wind_state:
            draw_wind(self.wind, self.trace.get('wind_velocity_ned_mps'), self.trace.get('wind_speed_mps'),
                      self.trace.get('wind_from_deg'), phase, integrated=self.trace.get('integrated', False),
                      heading_deg=wind_state[1])
            self.wind_state = wind_state

    def draw_state(self, frame):
        height = quantity(frame.get('height_agl_m'), ' m')
        altitude = quantity(frame.get('altitude_msl_m'), ' m')
        geographic = self.geographic or any(key in frame for key in ('north_distance_m', 'east_distance_m'))
        horizontal = position_components(frame, geographic)[:2]
        first, second = (quantity(value, ' m') for value in horizontal)
        speeds = ' / '.join(quantity(value, '', 2) for value in velocity_components(frame, geographic))
        pitch = quantity(frame.get('pitch_attitude_deg'), '°')
        roll = quantity(frame.get('roll_attitude_deg'), '°')
        bearing = frame.get('heading_deg')
        heading = quantity(bearing % 360 if finite(bearing) else None, '°', 1)
        left = quantity(frame.get('left_nacelle_deg'), '°')
        right = quantity(frame.get('right_nacelle_deg'), '°')
        pitch_status = frame.get('pitch_attitude_status')
        if pitch_status and pitch != 'unavailable':
            label = {'USER-PRESCRIBED': 'prescribed',
                     'APPROXIMATE STEADY-TRIM ESTIMATE — NOT DYNAMIC PITCH': 'trim estimate',
                     'FIXED TEST VALUE / SOFTWARE ASSUMPTION': 'assumed'}.get(pitch_status, pitch_status.lower())
            pitch += f' ({compact(label, 18)})'
        ground = ' · Grounded' if frame.get('contact_status') == 'GROUNDED' else ''
        alpha = quantity(frame.get('wing_alpha_deg'), '°')
        integrated = frame.get('integrated')
        alpha_readout = f'     Wing AoA  {alpha}' if integrated else ''
        axes = ('North', 'East', 'N / E / U') if geographic else ('Forward', 'Right', 'F / R / U')
        self.state_text.set_text(
            f'AGL  {height}     MSL  {altitude}{ground}\n'
            f'{axes[0]}  {first}     {axes[1]}  {second}\n'
            f'Ground velocity {axes[2]}  {speeds} m/s\n'
            f'Pitch  {pitch}     Roll  {roll}     Heading  {heading}\n'
            f'Nacelles  L {left}   /   R {right}{alpha_readout}'
        )

    def draw_scene(self, index, frame):
        from matplotlib.patches import FancyArrowPatch

        for artist in self.scene_artists:
            artist.remove()
        self.scene_artists = []
        for first, positions, trail in self.trails:
            shown = positions[:max(0, index - first + 1)]
            xs, ys = zip(*shown) if shown else ((), ())
            trail.set_data(xs, ys)

        horizontal, _, height = position_components(frame, self.geographic)
        if horizontal is None or height is None:
            self.attitude_note.set_text('Position unavailable')
            return
        if self.track_position:
            self.scene.set_xlim(horizontal - self.half_width, horizontal + self.half_width)
        pitch_value = frame.get('pitch_attitude_deg')
        pitch = radians(pitch_value) if finite(pitch_value) else 0
        self.attitude_note.set_text('Pitch unavailable · Outline shown level' if not finite(pitch_value) else '')
        scale = self.span * .068
        position = (horizontal, height + .46 * scale)
        self.scene_artists.extend(self.scene.plot(horizontal, height, 'o', color=CYAN, markersize=2.4, zorder=4))
        self.scene_artists.extend(draw_aircraft(self.scene, frame, position, scale, pitch))
        roll = frame.get('roll_attitude_deg')
        if finite(roll):
            # Rear-view wing line and level reference, independent of the side-view pitch.
            cx, cy = .924, .866
            aspect = self.scene.bbox.width / self.scene.bbox.height
            dx, dy = .042 * cos(radians(roll)), -.042 * sin(radians(roll)) * aspect
            axes = self.scene.transAxes
            self.scene_artists.extend(self.scene.plot((cx - .047, cx + .047), (cy, cy), color=MUTED,
                                                      ls=':', lw=.8, transform=axes))
            self.scene_artists.extend(self.scene.plot((cx - dx, cx + dx), (cy - dy, cy + dy), color=WHITE,
                                                      lw=1.3, transform=axes))
            self.scene_artists.append(self.scene.text(cx, .785, 'Roll view', transform=axes, ha='center',
                                                      color=MUTED, fontsize=8))
        anchors = nacelle_roots(position, scale, pitch)
        anchors['center'] = body_point(position, scale, pitch, (0, -.27))
        anchors['wing'] = body_point(position, scale, pitch, (.93, .37))
        for force in self.forces[index]:
            if force.direction is None or not force.value_n or force.status == 'unavailable':
                continue
            start = anchors.get(force.anchor, position)
            if force.label == 'Net vertical':
                start = body_point(position, scale, pitch, (2.36, -.15))
            color, linestyle = STYLES[force.status]
            dx, dy = (component * force.value_n * self.force_scale for component in force.direction)
            length = hypot(dx, dy)
            if length < self.span * 1e-7:
                continue
            end = (start[0] + dx, start[1] + dy)
            arrow = FancyArrowPatch(start, end, arrowstyle='-|>', color=color, linestyle=linestyle,
                                    lw=1.25, mutation_scale=9 if length > self.span * .024 else 5,
                                    shrinkA=0, shrinkB=0, zorder=8)
            self.scene.add_patch(arrow)
            self.scene_artists.append(arrow)
            if length >= self.span * .026:
                offset = (-4, 2) if force.anchor == 'left' else (4, 2)
                align = 'right' if force.anchor == 'left' else 'left'
                label = self.scene.annotate(force_tag(force.label), end, xytext=offset, ha=align,
                                            textcoords='offset points', color=color, fontsize=8, zorder=10,
                                            bbox={'fc': BG, 'ec': 'none', 'pad': 1.05, 'alpha': .88})
                self.scene_artists.append(label)

    def draw_force_readout(self, forces):
        for item in self.force_text:
            item.remove()
        self.force_text = []
        if not forces:
            self.force_text.append(self.figure.text(.438, .291, 'Loads unavailable in this phase',
                                                    color=MUTED, fontsize=9))
        for i, force in enumerate(forces):
            col, row = divmod(i, 3)
            x = .438 + col * .265
            y = .294 - row * .030
            color = STYLES[force.status][0]
            if force.value_n is None or abs(force.value_n) < 1000:
                value = quantity(force.value_n, ' N', 1)
            else:
                value = quantity(force.value_n / 1000, ' kN', 2)
            status = force.status.upper() if force.value_n is not None else ''
            if force.value_n and (force.direction is None or force.direction == (0, 0)):
                status += ' · direction unavailable' if force.direction is None else ' · out of plane'
            self.force_text.append(self.figure.text(
                x, y, f'{force.label}  {value}' + (f' · {status}' if status else ''),
                color=color, fontsize=8.7, va='top',
            ))
            note = force.source if force.value_n is not None else force.reason
            if note:
                self.force_text.append(self.figure.text(x, y - .014, compact(note, 46),
                                                        color=MUTED, fontsize=7.3, va='top'))


class PlaybackControls:
    def __init__(self, view):
        from matplotlib.widgets import Button, Slider

        self.view = view
        figure = view.figure
        self.time = 0.0
        self.previous_time = monotonic()
        self.playing = False
        self.play = Button(figure.add_axes((.052, .039, .082, .043)), 'Play', color=PANEL, hovercolor=GRID)
        self.reset = Button(figure.add_axes((.144, .039, .079, .043)), 'Reset', color=PANEL, hovercolor=GRID)
        self.speed = Slider(figure.add_axes((.326, .045, .202, .030)), 'Playback speed',
                            PLAYBACK_SPEEDS[0], PLAYBACK_SPEEDS[-1], valinit=DEFAULT_PLAYBACK_SPEED,
                            valstep=PLAYBACK_SPEEDS,
                            valfmt='%g×', color=CYAN, track_color=GRID, initcolor=MUTED)
        for label in (self.play.label, self.reset.label, self.speed.label, self.speed.valtext):
            label.set(color=WHITE, fontsize=9)
        self.play.on_clicked(self.toggle)
        self.reset.on_clicked(self.restart)
        self.timer = figure.canvas.new_timer(interval=30)
        self.timer.add_callback(self.tick)
        figure.canvas.mpl_connect('button_press_event', self.seek)
        figure.canvas.mpl_connect('close_event', lambda event: self.timer.stop())

    def display(self):
        self.view.render_at(self.time)
        self.view.figure.canvas.draw_idle()

    def toggle(self, event):
        self.playing = not self.playing
        self.play.label.set_text('Pause' if self.playing else 'Play')
        if self.playing:
            if self.time >= self.view.timeline.duration:
                self.time = 0.0
            self.previous_time = monotonic()
            self.timer.start()
        else:
            self.timer.stop()
        self.display()

    def restart(self, event):
        self.time = 0.0
        self.previous_time = monotonic()
        self.display()

    def seek(self, event):
        if event.inaxes is not self.view.timeline_ax or event.xdata is None or event.button != 1:
            return
        phase_index = min(int(event.xdata), len(PHASES) - 1)
        bounds = self.view.timeline.phase_ranges.get(PHASES[phase_index])
        if bounds is None:
            return
        first, last = bounds
        offsets = self.view.timeline.offsets
        fraction = min(1.0, (event.xdata - phase_index) / .965)
        self.time = offsets[first] + fraction * (offsets[last] - offsets[first])
        self.previous_time = monotonic()
        self.display()

    def tick(self):
        now = monotonic()
        self.time = min(self.view.timeline.duration, self.time + (now - self.previous_time) * self.speed.val)
        self.previous_time = now
        if self.time >= self.view.timeline.duration:
            self.toggle(None)
        else:
            self.display()


def export_gif(trace, export_path):
    """Save sampled playback frames using Matplotlib's headless canvas and Pillow."""
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure
    from PIL import Image

    path = Path(export_path).expanduser()
    if path.suffix.lower() != '.gif':
        raise ValueError('Animation export requires a .gif output path.')
    figure = Figure(figsize=FIGURE_SIZE, dpi=76)
    canvas = FigureCanvasAgg(figure)
    view = AnimationView(figure, trace)
    timeline = view.timeline
    interval = max(1 / 12, timeline.duration / 320)
    times = {i * interval for i in range(int(timeline.duration / interval) + 1)}
    times.update(timeline.offsets[i] for bounds in timeline.phase_ranges.values() for i in bounds)
    times = sorted(t for t in times if t < timeline.duration)
    durations = [max(10, round((end - start) * 100 / DEFAULT_PLAYBACK_SPEED) * 10)
                 for start, end in zip(times, [*times[1:], timeline.duration])]
    images = []
    for playback_time in times:
        view.render_at(playback_time)
        canvas.draw()
        image = Image.frombuffer('RGBA', canvas.get_width_height(), canvas.buffer_rgba(), 'raw', 'RGBA', 0, 1)
        images.append(image.convert('RGB').quantize(colors=128))

    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(suffix='.gif', dir=path.parent, delete=False) as temporary:
        temporary_path = Path(temporary.name)
    try:
        images[0].save(temporary_path, save_all=True, append_images=images[1:], duration=durations,
                       loop=0, disposal=2)
        temporary_path.replace(path)
    finally:
        temporary_path.unlink(missing_ok=True)
    return path


def export_html(trace, path):
    """Save a standalone browser player with adjustable playback speed."""
    timeline = PlaybackTimeline(trace['frames'])
    geographic = geographic_view(trace)
    frames = []
    for index, (offset, frame) in enumerate(zip(timeline.offsets, timeline.frames)):
        final = index == len(timeline.frames) - 1
        status, _ = phase_status(frame, trace, final)
        attitude = tuple(frame.get(key) for key in ('pitch_attitude_deg', 'roll_attitude_deg', 'heading_deg'))
        frames.append(dict(
            offset=offset, time=frame['simulation_time_s'], phase=frame['phase'],
            status=status, detail=status_detail(frame, trace, final), trajectory=trajectory_style(frame),
            position=position_components(frame, geographic), velocity=velocity_components(frame, geographic),
            geographicPosition=position_components(frame, True), geographicVelocity=velocity_components(frame, True),
            altitudeMSL=frame.get('altitude_msl_m'), groundElevationMSL=frame.get('ground_elevation_msl_m'),
            attitude=[*attitude[:2], attitude[2] % 360 if finite(attitude[2]) else None],
            nacelles=[frame.get(f'{side}_nacelle_deg') for side in ('left', 'right')],
            wing_alpha=frame.get('wing_alpha_deg'),
            forces=[asdict(force) for force in force_readouts(frame)],
            rotors=[dict(axes=frame.get(f'{side}_mast_force_axes_body'),
                         h=asdict(_rotor_in_plane(frame, side, 'h')), y=asdict(_rotor_in_plane(frame, side, 'y')))
                    for side in ('left', 'right')],
        ))
    data = dict(
        frames=frames, duration=timeline.duration, geographic=geographic,
        mastScale=rotor_force_scale(timeline.frames),
        defaultSpeed=DEFAULT_PLAYBACK_SPEED, speedOptions=PLAYBACK_SPEEDS,
        phaseTiming={phase: phase_timing(trace, timeline, phase) for phase in PHASES},
        wind=dict(speed=trace.get('wind_speed_mps'), bearing=trace.get('wind_from_deg'),
                  velocity=trace.get('wind_velocity_ned_mps')),
        note=' '.join(trace.get('assumptions', ())),
    )
    template = Path(__file__).with_name('tmpe_animation_player.html').read_text(encoding='utf-8')
    payload = json.dumps(data, allow_nan=False, separators=(',', ':')).replace('<', '\\u003c')
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode='w', encoding='utf-8', suffix='.html', dir=path.parent, delete=False) as temporary:
        temporary_path = Path(temporary.name)
        try:
            temporary.write(template.replace('/* TMPE PLAYBACK DATA */', payload))
            temporary.close()
            temporary_path.replace(path)
        finally:
            temporary_path.unlink(missing_ok=True)
    return path


def display_animation(trace):
    from matplotlib.backend_bases import FigureManagerBase
    from matplotlib import pyplot as plt

    figure = plt.figure(figsize=FIGURE_SIZE, dpi=90)
    try:
        manager = figure.canvas.manager
        if manager is None or type(manager).show is FigureManagerBase.show:
            return False
        manager.set_window_title('TMPE · XV-15 flight visualization')
        view = AnimationView(figure, trace)
        controls = PlaybackControls(view)
        controls.toggle(None)
        plt.show(block=True)
        return True
    finally:
        plt.close(figure)


def show_animation(trace, *, export_path=None, display=True, default_export_path=None):
    """Start playback or save it to the requested or default location."""
    fallback = DEFAULT_EXPORT_PATH if default_export_path is None else default_export_path
    path = None if export_path is None else save_animation(trace, export_path)
    if display:
        try:
            if display_animation(trace):
                return path
        except ImportError:
            path = path or save_animation(trace, fallback)
            if path.suffix.lower() == '.html':
                display_html(path)
        except (OSError, RuntimeError):
            pass
    return path or save_animation(trace, fallback)


def display_html(path):
    """Open the local player from a graphical session without Matplotlib."""
    if environ.get('MPLBACKEND', '').lower() == 'agg' or environ.get('CI'):
        return
    from subprocess import DEVNULL, TimeoutExpired, run

    try:
        if sys.platform == 'win32':
            from os import startfile

            startfile(path)
        elif sys.platform == 'darwin' and not environ.get('SSH_CONNECTION'):
            run(('open', path.as_uri()), stdout=DEVNULL, stderr=DEVNULL, timeout=5, check=False)
        elif environ.get('DISPLAY') or environ.get('WAYLAND_DISPLAY'):
            run(('xdg-open', path.as_uri()), stdout=DEVNULL, stderr=DEVNULL, timeout=5, check=False)
    except (OSError, TimeoutExpired):
        pass  # The saved player is still available to open directly.


def save_animation(trace, export_path):
    path = Path(export_path).expanduser().resolve()
    if path.suffix.lower() == '.html':
        path = export_html(trace, path)
    elif path.suffix.lower() == '.gif':
        try:
            path = export_gif(trace, path)
        except ImportError:
            path = export_html(trace, path.with_suffix('.html'))
    else:
        raise ValueError('Animation export requires an .html or .gif output path.')
    speed_note = f' (fixed {DEFAULT_PLAYBACK_SPEED:g}× playback)' if path.suffix.lower() == '.gif' else ''
    print(f'Animation saved — {path}{speed_note}')
    return path

"""Chart readings of computed HTR XV-15 steady-level fuselage pitch."""

from bisect import bisect_left
import math


MPS_PER_KNOT = 1852 / 3600
TRIM_PITCH_SOURCE = ('Additional existing source | NASA D210-11360-1, Figure 3.6.3, printed p. 248 (PDF page 271) | '
                     'HTR XV-15 computed steady-level trim')
TRIM_PITCH_CONDITIONS = ('Aft CG, standard sea-level conditions, 6154 kg (13,568 lb) gross weight, 40° flaps, '
                         'study cyclic blade-load minimization schedule')
TRIM_PITCH_UNCERTAINTY = ('Digitized marker centers, approximately ±1.5 kt and ±0.5° reading uncertainty. '
                          'Interpolation and configuration differences add uncertainty.')

# NASA D210-11360-1 Fig. 3.6.3, p. 248, under the conditions above.
# https://ntrs.nasa.gov/api/citations/19800009766/downloads/19800009766.pdf#page=271
# Read the marker centers in a 1700 px-wide PDF render using the 40 kt and
# 10° grid spacing (approximately 174 and 177 px). Round to 1 kt and 0.5°.
# The grid edges at 0 and 200 kt anchor markers centered on those limits.
# Omit line tails beyond the last plotted markers. The curves are computed
# trim for the hingeless-rotor study, with the reading uncertainty above.
# Section 3.2.2 p. 164 defines 0° forward and 90° up, matching TMPE nacelle
# angle. Mast angle in the rotor model is separately 90° minus nacelle angle.
# Each entry is (airspeed in knots, nose-up-positive fuselage pitch in degrees).
TRIM_PITCH_CURVES = {
    0: ((100, 11.5), (120, 6.0), (140, 1.0), (160, -1.5), (180, -3.0), (200, -4.0)),
    15: ((87, 24.5), (100, 10.5), (119, 3.5), (139, -0.5), (160, -3.0), (180, -5.0), (200, -6.5)),
    30: ((87, 22.0), (101, 8.5), (120, 2.5), (139, -2.0), (159, -4.5), (180, -7.0)),
    45: ((68, 28.5), (83, 17.0), (100, 7.0), (120, 0.5), (139, -3.5), (160, -6.5)),
    60: ((43, 24.0), (63, 19.0), (80, 10.5), (100, 3.5), (120, -2.0), (140, -6.5)),
    75: ((0, 15.0), (40, 11.0), (60, 8.0), (80, 3.5), (100, -2.0), (120, -7.5)),
    90: ((0, 1.5), (40, -2.0), (60, -5.0), (80, -8.5), (101, -12.0)),
}


def linear_pitch(value, lower, upper):
    x0, pitch0 = lower
    x1, pitch1 = upper
    return pitch0 + (value - x0) * (pitch1 - pitch0) / (x1 - x0)


def curve_pitch(points, airspeed_kt):
    index = bisect_left(points, (airspeed_kt,))
    if points[index][0] == airspeed_kt:
        return points[index][1]
    return linear_pitch(airspeed_kt, points[index - 1], points[index])


def _trim_pitch_coverage(airspeed_kt, nacelle_deg):
    if not TRIM_PITCH_CURVES:
        return None, 'NASA trim pitch dataset unavailable until digitized'
    angles = tuple(TRIM_PITCH_CURVES)
    if not math.isfinite(nacelle_deg) or not angles[0] <= nacelle_deg <= angles[-1]:
        return None, f'Nacelle angle {nacelle_deg:g}° is outside digitized coverage ({angles[0]}–{angles[-1]}°)'
    if not math.isfinite(airspeed_kt):
        return None, 'NASA trim estimate requires finite airspeed in knots'

    index = bisect_left(angles, nacelle_deg)
    upper_angle = angles[index]
    lower_angle = upper_angle if upper_angle == nacelle_deg else angles[index - 1]
    lower_curve, upper_curve = TRIM_PITCH_CURVES[lower_angle], TRIM_PITCH_CURVES[upper_angle]
    low_speed = max(lower_curve[0][0], upper_curve[0][0])
    high_speed = min(lower_curve[-1][0], upper_curve[-1][0])
    if not low_speed <= airspeed_kt <= high_speed:
        coverage = (f'the {lower_angle}° curve' if lower_angle == upper_angle else
                    f'the shared {lower_angle}° and {upper_angle}° curves')
        return None, f'Airspeed {airspeed_kt:.4g} kt is outside digitized coverage ({low_speed}–{high_speed} kt) for {coverage}'
    return (lower_angle, upper_angle), ''


def trim_pitch_coverage_reason(airspeed_kt, nacelle_deg):
    """Check the chart domain without interpolating or assigning a pitch."""
    _, reason = _trim_pitch_coverage(airspeed_kt, nacelle_deg)
    return reason


def estimate_trim_pitch(airspeed_kt, nacelle_deg):
    """Interpolate inside one curve or the shared span of adjacent curves."""
    angles, reason = _trim_pitch_coverage(airspeed_kt, nacelle_deg)
    if angles is None:
        return None, reason

    lower_angle, upper_angle = angles
    lower_pitch = curve_pitch(TRIM_PITCH_CURVES[lower_angle], airspeed_kt)
    if lower_angle == upper_angle:
        return lower_pitch, ''
    upper_pitch = curve_pitch(TRIM_PITCH_CURVES[upper_angle], airspeed_kt)
    return linear_pitch(nacelle_deg, (lower_angle, lower_pitch), (upper_angle, upper_pitch)), ''

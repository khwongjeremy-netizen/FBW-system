"""XV-15 rotor inflow calculations and source-backed inputs."""

import csv
import math
from pathlib import Path


DATA_PATH = Path(__file__).resolve().parent / 'data(v.2)' / 'xv15_hy_inflow.csv'
K_COEFFICIENTS = ('MUL0', 'MUH1', 'KMU1', 'KMU2', 'KMUSF')
with DATA_PATH.open(newline='', encoding='utf-8') as stream:
    REPORTED = {
        row['field']: float(row['value'])
        for row in csv.DictReader(stream) if row['status'] == 'REPORTED'
    }


def rotor_input_number(value, *, positive=False):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        finite = math.isfinite(value)
    except OverflowError:
        return None
    if not finite:
        return None
    return None if positive and value <= 0 else value


def calculate_xv15_inflow_distribution(mu, beta_f_rad, *, coefficients=None):
    """Calculate K_R/L from CR-166536 p. A-29 and fuselage sideslip in radians."""
    if coefficients is None:
        coefficients = tuple(REPORTED.get(symbol) for symbol in K_COEFFICIENTS)
    if not isinstance(coefficients, (tuple, list)) or len(coefficients) != len(K_COEFFICIENTS):
        return None, 'Requires MUL0, MUH1, KMU1, KMU2 and KMUSF in that order'
    missing = [symbol for symbol, value in zip(K_COEFFICIENTS, coefficients)
               if rotor_input_number(value) is None]
    if missing:
        return None, 'UNRESOLVED report constants: ' + ', '.join(missing)
    mul0, muh1, kmu1, kmu2, kmusf = coefficients
    if (rotor_input_number(mu) is None or mu < 0 or rotor_input_number(beta_f_rad) is None
            or not 0 <= mul0 <= muh1):
        return None, 'Requires a finite sideslip, nonnegative μ and ordered nonnegative breakpoints'

    low_speed = kmusf + (kmu1 - kmusf) * abs(math.cos(beta_f_rad)**3)
    # At a breakpoint use the common limit of the adjacent branches on p. A-29.
    increment = kmu2 * max(0, min(mu, muh1) - mul0)
    value = rotor_input_number(low_speed + increment)
    return value, '' if value is not None else 'Calculated K is nonfinite'


def calculate_xv15_inflow_corrections(*, radius_m, hub_height_m, body_u_mps, body_v_mps,
                                     left_hub_body_mps, right_hub_body_mps, right_omega_rad_s):
    """Evaluate the verified branches of Fig. A1-2 for the paired rotor state."""
    washout = None
    neutral_ground_effect = False
    washout_reason = 'Requires body U and V and the GEWASH coefficient'
    if all(rotor_input_number(value) is not None for value in (body_u_mps, body_v_mps)):
        horizontal_speed = math.hypot(body_u_mps, body_v_mps)
        # The washout coefficient multiplies the speed numerically in ft/s.
        if 'GEWASH' in REPORTED:
            washout = math.exp(REPORTED['GEWASH'] * (horizontal_speed / 0.3048))
            washout_reason = ''
            neutral_ground_effect = washout <= REPORTED['ground_washout_cutoff']
        elif horizontal_speed == 0:
            washout = 1.0
            washout_reason = ''
        else:
            washout_reason = 'UNRESOLVED GEWASH coefficient for the current condition'
        neutral_ground_effect |= body_u_mps >= REPORTED['ground_effect_washed_out_speed'] * 0.3048

    average_u = average_v = None
    denominator = None
    if all(rotor_input_number(value, positive=True) is not None for value in (radius_m, right_omega_rad_s)):
        denominator = rotor_input_number(2 * right_omega_rad_s * radius_m, positive=True)
    if denominator is not None and left_hub_body_mps is not None and right_hub_body_mps is not None:
        left_u, left_v, _ = left_hub_body_mps
        right_u, right_v, _ = right_hub_body_mps
        if all(rotor_input_number(value) is not None for value in (left_u, right_u)):
            average_u = rotor_input_number((left_u + right_u) / denominator)
        if all(rotor_input_number(value) is not None for value in (left_v, right_v)):
            average_v = rotor_input_number((left_v + right_v) / denominator)

    side_by_side = 0.0 if average_u is not None and abs(average_u) == REPORTED['X_SS_zero_advance_ratio'] else None
    sfwash = REPORTED.get('SFWASH')
    neutral_tandem = (average_v == 0 or (sfwash is not None and rotor_input_number(body_u_mps) is not None
                                         and body_u_mps >= sfwash * 0.3048))
    values, reasons = {}, {}
    for side, leading in (('left', average_v is not None and average_v < 0),
                          ('right', average_v is not None and average_v >= 0)):
        height = hub_height_m.get(side) if hub_height_m is not None else None
        ground_effect = None
        ground_reason = 'Requires measured hub height above ground and rotor radius'
        if neutral_ground_effect:
            ground_effect = 1.0
            ground_reason = ''
        elif (rotor_input_number(height) is not None and height >= 0
              and rotor_input_number(radius_m, positive=True) is not None):
            ground_effect = min(1.0, 1 - REPORTED['GECON1'] * math.exp(REPORTED['GECON2'] * height / (2 * radius_m)))
            ground_reason = ''

        tandem = 0.0 if leading or neutral_tandem else None
        values[side] = dict(ground_effect_factor=ground_effect, washout=washout,
                            side_by_side_factor=side_by_side, tandem_factor=tandem)
        reasons[side] = dict(ground_effect_factor=ground_reason, washout=washout_reason,
                             side_by_side_factor='' if side_by_side is not None else
                             'UNRESOLVED Table 1-III lookup for the current paired hub flow',
                             tandem_factor='' if tandem is not None else
                             'UNRESOLVED Table 1-II lookup or SFWASH branch for the current paired hub flow')
    return values, reasons


def calculate_xv15_induced_inflow(*, thrust_n, dn_n, mu, lambda_zero, tip_loss_factor,
                                 ground_effect_factor, washout, side_by_side_factor, tandem_factor,
                                 report_equation=False):
    """Solve the Fig. A1-3 inner iteration for a supplied mast-axis thrust."""
    inputs = ((thrust_n, 'T'), (dn_n, 'DN'), (mu, 'μ'), (lambda_zero, 'λ₀'),
              (tip_loss_factor, 'B'), (ground_effect_factor, 'G'),
              (side_by_side_factor, 'X_SS'), (tandem_factor, 'X_SF'))
    # When G=1, WASHOUT cancels in the printed correction multiplier.
    use_washout = not (report_equation and ground_effect_factor == 1)
    if use_washout:
        inputs += ((washout, 'WASHOUT'),)
    missing = [label for value, label in inputs if rotor_input_number(value) is None]
    if missing:
        return None, None, 'UNAVAILABLE', 'Missing or invalid: ' + ', '.join(missing)
    if thrust_n < 0 or dn_n <= 0 or mu < 0 or tip_loss_factor <= 0:
        return None, None, 'UNAVAILABLE', 'Requires nonnegative T and μ, positive DN and positive B'
    scale = rotor_input_number(2 * tip_loss_factor * tip_loss_factor * dn_n, positive=True)
    q3 = rotor_input_number(thrust_n / scale) if scale is not None else None
    q5_denominator = rotor_input_number(q3 + 8 * mu * mu, positive=True) if q3 is not None else None
    if q5_denominator is None:
        return None, None, 'UNAVAILABLE', 'Fig. A1-3 initialization has no finite Q3 and positive Q5 denominator'
    root_q3 = math.sqrt(q3)
    q5 = REPORTED['inflow_wake_coefficient'] * q3 * (root_q3 / q5_denominator)
    total = lambda_zero + q3 * root_q3
    ground_multiplier = 1 - (1 - ground_effect_factor) * washout if use_washout else 1.0
    numerator = q3 * ground_multiplier * (1 + side_by_side_factor + tandem_factor)

    # The isolated-rotor expression on p. 13 puts the Q5 correction in the
    # denominator, with a minus before (8/3) λ|λ|. Keep the legacy choices for
    # direct callers. The indexed A-24 diagram renders ambiguous grouping/signs.
    correction_sign = -1 if report_equation else 1
    absolute_tolerance = REPORTED['inflow_convergence_absolute'] if report_equation else .0001
    iteration_limit = int(REPORTED['inflow_iteration_test_limit'])
    for count in range(1, iteration_limit + 2):
        total_squared = total * total
        correction_denominator = rotor_input_number(q3 + 8 * total_squared, positive=True)
        if correction_denominator is None:
            return None, count, 'UNAVAILABLE', 'Fig. A1-3 has a singular or nonfinite wake-correction denominator'
        correction = q5 * ((q3 + correction_sign * (8 / 3) * total * abs(total)) / correction_denominator)
        axial_inflow = math.sqrt(REPORTED['inflow_lambda_squared_factor']) * total
        denominator = rotor_input_number(math.hypot(mu, axial_inflow) + correction, positive=True)
        if denominator is None:
            return None, count, 'UNAVAILABLE', 'Fig. A1-3 requires a finite positive inflow denominator'
        q1 = lambda_zero + numerator / denominator
        induced = rotor_input_number(q1 - lambda_zero)
        total = REPORTED['inflow_relaxation_new'] * q1 + REPORTED['inflow_relaxation_old'] * total
        if induced is None or not math.isfinite(total):
            return None, count, 'UNAVAILABLE', 'Fig. A1-3 produced nonfinite inflow'
        tolerance = REPORTED['inflow_convergence_relative'] * abs(induced) + absolute_tolerance
        if count <= iteration_limit and abs(q1 - total) <= tolerance:
            return induced, count, 'CONVERGED', ''
    return None, count, 'NOT CONVERGED', 'Fig. A1-3 iteration limit exceeded'

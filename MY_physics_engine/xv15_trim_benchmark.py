"""The CR-166537 A-31 GTRS trim benchmark and its runtime comparisons."""

import csv
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace


TRIM_DATA_PATH = Path(__file__).with_name('data(v.2)') / 'xv15_hy_trim_benchmark.csv'
TRIM_SOURCE = 'TR-1195-1 p. A-31, Aircraft Trim Flight Conditions'
with TRIM_DATA_PATH.open(encoding='utf-8', newline='') as stream:
    TRIM_RECORDS = tuple(csv.DictReader(stream))


def _printed_values(scope):
    return {row['field']: row['reported_value'] for row in TRIM_RECORDS
            if row['scope'] == scope and row['data_status'] == 'reported'}


TRIM = _printed_values('aircraft')
TRIM['body_velocity_fps'] = tuple(TRIM[f'body_{axis}_fps'] for axis in 'uvw')
TRIM['body_rates_deg_s'] = tuple(TRIM[f'body_{axis}_deg_s'] for axis in 'pqr')
COMMON_PRINTED = _printed_values('both_rotors')
TRIM_ROTORS = {side: COMMON_PRINTED | _printed_values(side) for side in ('left', 'right')}
FT_M = .3048  # International foot.
LB_KG = .45359237  # International pound.
LBF_N = LB_KG * 9.80665  # Standard gravity.
SLUG_FT3_KG_M3 = LBF_N / FT_M**4  # One slug = lbf s²/ft.
MPS_PER_KNOT = 1852 / 3600

A31_HY_LABEL = 'NASA-reported reference'
A31_HY_CONDITION = (
    f"{TRIM['calibrated_airspeed_kt']} kt calibrated | {float(TRIM['airspeed_kt']):g} kt true | "
    f"{float(TRIM['nacelle_deg']):g}° nacelle / "
    f"{float(TRIM['mast_deg']):g}° mast | {float(TRIM['gross_weight_lb']):,.0f} lb | "
    f"{float(TRIM['altitude_ft']):,.0f} ft | {float(TRIM['rpm']):g} rpm | "
    f"{TRIM['flap_deg']}° flap | {TRIM['flaperon_deg']}° flaperon | {TRIM['alpha_deg']}° angle of attack"
)


def _a31_condition_match(row, ground_elevation_m):
    """Compare the listed benchmark conditions against the Phase 2 scenario."""
    def finite(value):
        return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)

    height = row.get('height_agl_m')
    altitude = height + ground_elevation_m if finite(height) and finite(ground_elevation_m) else None
    checks = [
        ('True airspeed', row.get('spatial_airspeed_mps'), 'airspeed_kt', MPS_PER_KNOT, 'kt'),
        ('Gross weight', row.get('mass_kg'), 'gross_weight_lb', LB_KG, 'lb'),
        ('MSL altitude', altitude, 'altitude_ft', FT_M, 'ft'),
        ('Flap', row.get('flap_deg'), 'flap_deg', 1, '°'),
        ('Flaperon', row.get('flaperon_deg'), 'flaperon_deg', 1, '°'),
        ('Angle of attack', row.get('fuselage_alpha_deg'), 'alpha_deg', 1, '°'),
    ]
    if 'gamma_deg' in row:
        checks.append(('Flight path angle', row['gamma_deg'], 'flight_path_deg', 1, '°'))
    for side in ('left', 'right'):
        checks.extend((
            (f'{side.title()} nacelle', row.get(f'{side}_nacelle_deg'), 'nacelle_deg', 1, '°'),
            (f'{side.title()} mast', row.get(f'{side}_beta_m_deg'), 'mast_deg', 1, '°'),
            (f'{side.title()} rotor speed', row.get(f'{side}_rotor_rpm'), 'rpm', 1, 'rpm'),
        ))
    differences = []
    for label, actual, key, factor, unit in checks:
        expected = float(TRIM[key])
        # The flight-path and angle-of-attack rows print three decimal places.
        tolerance = .0005 if key in ('alpha_deg', 'flight_path_deg') else 1e-12
        if not finite(actual):
            differences.append(f'{label} unavailable')
        elif not math.isclose(actual, expected * factor, rel_tol=1e-12, abs_tol=tolerance):
            differences.append(f'{label} {actual / factor:.8g} {unit}, reference {expected:g} {unit}')
    return ('condition mismatch', ' | '.join(differences)) if differences else ('condition match', '')


def a31_hy_reference(row=None, *, ground_elevation_m=None):
    """Return display metadata for the fixed, per-rotor mast-axis H/Y reference."""
    match, reason = (None, '') if row is None else _a31_condition_match(row, ground_elevation_m)
    h_lbf, y_lbf = (float(COMMON_PRINTED[key]) for key in ('h_lbf', 'y_lbf'))
    return dict(a31_reference_label=A31_HY_LABEL,
                a31_reference_source=f'NASA CR-166537, {TRIM_SOURCE}',
                a31_reference_condition=A31_HY_CONDITION,
                a31_reference_h_lbf=h_lbf, a31_reference_y_lbf=y_lbf,
                a31_reference_h_n=h_lbf * LBF_N, a31_reference_y_n=y_lbf * LBF_N,
                a31_reference_match_status=match, a31_reference_match_reason=reason)


A31_HY_FIELDS = tuple(a31_hy_reference())


def report_a31_hy_reference(reference=None):
    reference = a31_hy_reference() if reference is None else reference
    print(reference['a31_reference_label'])
    print(reference['a31_reference_source'])
    print('Fixed GTRS trim benchmark for the printed operating condition.')
    print(reference['a31_reference_condition'])
    density = float(TRIM['density_slug_ft3'])
    print(f"Air density {density:.6f} slug/ft³ ({density * SLUG_FT3_KG_M3:.6f} kg/m³) | "
          f"Outside air {TRIM['outside_temp_c']}°C | Pitch {TRIM['pitch_deg']}°")
    u, v, w = TRIM['body_velocity_fps']
    print(f'Body velocity | U = {u}, V ≈ 0 ({v} printed), W = {w} ft/s')
    print(f"Swashplate, both rotors | θ₀ = {COMMON_PRINTED['theta0_deg']}°, "
          f"B₁ = {COMMON_PRINTED['b1_deg']}°, A₁ = {COMMON_PRINTED['a1_deg']}°")
    print(f"Per rotor in local mast axes | NASA-REPORTED REFERENCE — H = {reference['a31_reference_h_lbf']:.2f} lbf "
          f"({reference['a31_reference_h_n']:.3f} N), Y = {reference['a31_reference_y_lbf']:.2f} lbf "
          f"({reference['a31_reference_y_n']:.3f} N)")
    for side, rotor in TRIM_ROTORS.items():
        thrust = float(rotor['thrust_lbf'])
        induced = float(rotor['induced_velocity_fps'])
        print(f"{side.title()} rotor | T = {thrust:.2f} lbf ({thrust * LBF_N:.3f} N) | "
              f"Induced velocity {induced:.4f} ft/s ({induced * FT_M:.6f} m/s)")
    print(f"Both rotors | μ = {COMMON_PRINTED['advance_ratio']} | Inflow ratio {COMMON_PRINTED['total_inflow_ratio']} | "
          f"CT = {COMMON_PRINTED['ct']} | Blade CD = {COMMON_PRINTED['cd']} | Coning {COMMON_PRINTED['coning_deg']}° | "
          f"Longitudinal flapping A₁ = {COMMON_PRINTED['longitudinal_flap_deg']}°")
    if reference['a31_reference_match_status']:
        reason = reference['a31_reference_match_reason']
        print(reference['a31_reference_match_status'] + (f' — {reason}' if reason else ''))


def evaluate_a31_shaft_power(inputs, initial_flow, flow_at_trim, calculate_shaft_power):
    """Condition the rotor-flow calculation on A-31 thrust and steady flap angles."""
    conditioned = {}
    for side, reported in TRIM_ROTORS.items():
        point = getattr(inputs, side)
        state = point.in_plane_state
        xi = initial_flow.get(f'{side}_wind_azimuth_rad')
        a_wind = b_wind = None
        if xi is not None:
            # Invert the A-29 wind-mast to mast flap transform.
            a_mast = math.radians(float(reported['longitudinal_flap_deg']))
            b_mast = math.radians(float(reported['lateral_flap_deg']))
            a_wind = a_mast * math.cos(xi) - b_mast * math.sin(xi)
            b_wind = a_mast * math.sin(xi) + b_mast * math.cos(xi)
        flap_source = f'{TRIM_SOURCE}, printed A1/B1 treated as mast-axis flap angles'
        provenance = state.report_input_sources + (
            ('longitudinal_flap_rad', flap_source),
            ('lateral_flap_rad', flap_source),
        )
        active_segments = state.twist_active_segments
        if active_segments is None and state.twist_stations is None:
            active_segments = 8
            provenance += (('twist_active_segments', 'NASA CR-166535 p. I-3, XV-15 XNASEG'),)
        power_state = replace(state, longitudinal_flap_rad=a_wind, lateral_flap_rad=b_wind,
                              twist_active_segments=active_segments, report_input_sources=provenance)
        conditioned[side] = replace(point, t_n=float(reported['thrust_lbf']) * LBF_N,
                                    t_source=f'{TRIM_SOURCE}, printed rotor axial thrust',
                                    in_plane_state=power_state)
    flow = flow_at_trim(replace(inputs, **conditioned))

    results = {}
    for side, reported in TRIM_ROTORS.items():
        def value(key):
            return flow.get(f'{side}_{key}')

        power = calculate_shaft_power(
            shaft_omega_rad_s=value('rotor_omega_rad_s'), effective_tip_speed_mps=value('in_plane_effective_tip_speed_mps'),
            q6_n=value('in_plane_q6_n'), mu=flow.get(f'mu_{side}'), total_inflow=value('in_plane_total_inflow'),
            induced_inflow=value('in_plane_induced_inflow'), inflow_distribution=value('in_plane_inflow_distribution'),
            cs2=value('in_plane_cs2'), cc1=value('in_plane_cc1'), cc3=value('in_plane_derived_cc3'),
            lateral_cyclic_rad=value('in_plane_lateral_cyclic_wind_rad'),
            longitudinal_cyclic_rad=value('in_plane_longitudinal_cyclic_wind_rad'),
            longitudinal_flap_rad=value('in_plane_longitudinal_flap_rad'),
            lateral_flap_rad=value('in_plane_lateral_flap_rad'),
            p_hat=value('wind_mast_p_hat'), q_hat=value('wind_mast_q_hat'),
            profile_drag_factor=value('in_plane_profile_drag_factor'), coning_rad=value('in_plane_coning_rad'),
            delta3_tan=flow.get('rotor_delta3_tan'),
        )
        # Use the printed power and torque only after the aerodynamic calculation.
        reference_power = float(reported['power_shp'])
        reference_torque = float(reported['torque_ft_lbf'])
        torque_nm = power['shaft_torque_nm']
        torque_ft_lbf = None if torque_nm is None else torque_nm / (FT_M * LBF_N)
        power_shp = power['shaft_power_shp']
        results[side] = dict(power, shaft_torque_ft_lbf=torque_ft_lbf, reference_shp=reference_power,
                             reference_torque_ft_lbf=reference_torque,
                             power_error_pct=None if power_shp is None or not reference_power else
                             100 * (power_shp - reference_power) / reference_power,
                             torque_error_pct=None if torque_ft_lbf is None or not reference_torque else
                             100 * (torque_ft_lbf - reference_torque) / reference_torque)
    return results


def evaluate_xv15_trim_benchmark(aircraft, inputs_type, operating_point_type, in_plane_state_type, calculate_rotor_flow,
                                lateral_mast_tilt_deg, lateral_mast_tilt_source, *, blade_inputs=None,
                                use_report_geometry=False, calculate_shaft_power=None):
    """Compare A-31 with TMPE at the printed condition using the printed swashplate controls."""
    rpm = float(TRIM['rpm'])
    density = float(TRIM['density_slug_ft3']) * SLUG_FT3_KG_M3
    body_velocity = tuple(float(value) * FT_M for value in TRIM['body_velocity_fps'])
    body_rates = tuple(math.radians(float(value)) for value in TRIM['body_rates_deg_s'])
    mast = float(TRIM['mast_deg'])
    temperature = float(TRIM['outside_temp_c'])
    radius_source = 'rotor.xml'
    if use_report_geometry:
        with TRIM_DATA_PATH.with_name('xv15_hy_blade.csv').open(encoding='utf-8', newline='') as stream:
            geometry = {row['field']: row for row in csv.DictReader(stream) if row['scope'] == 'geometry'}
        radius = geometry['rotor_radius']
        radius_source = f"{radius['report']} p. {radius['printed_page']}"
        aircraft = SimpleNamespace(
            rotor_diameter_ft=2 * float(radius['reported_value']),
            rotor_blades_per_hub=float(geometry['blade_count']['reported_value']),
            blade_chord_ft=float(geometry['blade_chord']['reported_value']) / 12,
            rotor_delta3_deg=float(geometry['pitch_flap_coupling']['reported_value']),
            rotor_precone_deg=float(geometry['precone_rad']['reported_value']),
        )

    def point(side):
        reference = TRIM_ROTORS[side]
        control_source = f'NASA CR-166537, {TRIM_SOURCE}, printed swashplate angles'
        controls = dict(root_collective_rad=math.radians(float(reference['theta0_deg'])),
                        lateral_cyclic_mast_rad=math.radians(float(reference['a1_deg'])),
                        longitudinal_cyclic_mast_rad=math.radians(float(reference['b1_deg'])))
        state = in_plane_state_type() if blade_inputs is None else blade_inputs
        control_provenance = tuple((field, control_source) for field in controls)
        state = replace(state, source=' | '.join(filter(None, (state.source, control_source))),
                        induced_inflow=None,
                        report_input_sources=control_provenance + state.report_input_sources, **controls)
        return operating_point_type(rpm, rpm_source=TRIM_SOURCE, in_plane_state=state)

    inputs = inputs_type(TRIM_SOURCE, body_velocity_mps=body_velocity, body_rates_rad_s=body_rates,
                         lateral_mast_tilt_deg=lateral_mast_tilt_deg,
                         lateral_mast_tilt_source=lateral_mast_tilt_source,
                         left=point('left'), right=point('right'))

    def flow_at_trim(rotor_inputs):
        return calculate_rotor_flow(rotor_inputs, aircraft, mast, float(TRIM['pitch_deg']), None, None, density,
                                    temperature_c=temperature, in_plane_mode='equation')[1]

    independent = flow_at_trim(inputs)
    rows = []

    def comparison(side, quantity, printed, calculated, method, reason=''):
        rows.append(dict(side=side, quantity=quantity, printed=printed, calculated=calculated,
                         difference=None if calculated is None or printed is None else calculated - float(printed),
                         method=method, reason=reason if calculated is None else ''))

    for side, reported in TRIM_ROTORS.items():
        def value(key):
            return independent.get(f'{side}_{key}')

        dn = value('in_plane_dn_n')
        shaft_tip = value('rotor_shaft_tip_speed_mps')
        airspeed = independent['rotor_cg_airspeed_mps']
        advancing_tip = None
        if None not in (airspeed, shaft_tip):
            angle = math.radians(mast)
            advancing_tip = math.hypot(airspeed + shaft_tip * math.cos(angle), shaft_tip * math.sin(angle))
        comparison(side, 'shaft tip speed (ft/s)', None,
                   None if shaft_tip is None else shaft_tip / FT_M, 'shaft ΩR')
        comparison(side, 'advancing tip speed (ft/s)', reported['tip_speed_fps'],
                   None if advancing_tip is None else advancing_tip / FT_M, 'CR-166536 A-21')
        comparison(side, 'advancing tip Mach', reported['tip_mach'], value('rotor_tip_mach'), 'CR-166536 A-21')
        comparison(side, 'advance ratio', reported['advance_ratio'], independent[f'mu_{side}'], 'CR-166536 A-20',
                   value('advance_ratio_reason'))
        lambda_zero = value('in_plane_lambda_zero')
        tip = value('in_plane_effective_tip_speed_mps')
        induced_fps = float(reported['induced_velocity_fps'])
        replayed_total = None if lambda_zero is None or not tip else lambda_zero + induced_fps * FT_M / tip
        comparison(side, 'total inflow ratio', reported['total_inflow_ratio'], replayed_total,
                   'replay using printed induced speed', value('in_plane_lambda_zero_reason'))
        induced = value('in_plane_induced_velocity_mps')
        inflow_reason = value('in_plane_induced_convergence_reason')
        comparison(side, 'iterated induced speed (ft/s)', reported['induced_velocity_fps'],
                   None if induced is None else induced / FT_M, 'Fig. A1-3', inflow_reason)
        comparison(side, 'iterated total inflow ratio', reported['total_inflow_ratio'],
                   value('in_plane_total_inflow'), 'A-25 with iterated induced inflow', inflow_reason)
        comparison(side, 'axial thrust (lbf)', reported['thrust_lbf'],
                   None if dn is None else float(reported['ct']) * dn / LBF_N, 'printed CT × calculated DN')
        for force in ('h', 'y'):
            calculated = value(f'nasa_rotor_{force}_n')
            blockers = value(f'nasa_rotor_{force}_first_blockers')
            comparison(side, f'mast {force.upper()} (lbf)', reported[f'{force}_lbf'],
                       None if calculated is None else calculated / LBF_N, 'CR-166536 A-30–A-31',
                       blockers or value(f'nasa_rotor_{force}_n_reason'))
        comparison(side, 'CT', reported['ct'], None if dn is None else float(reported['thrust_lbf']) * LBF_N / dn,
                   'replay using printed thrust / DN')
        comparison(side, 'blade CD', reported['cd'], value('in_plane_blade_cd'),
                   'CR-166536 A-22', value('in_plane_blade_cd_reason'))
        coning = value('in_plane_derived_coning_rad')
        comparison(side, 'operating coning (deg)', reported['coning_deg'], None if coning is None else math.degrees(coning),
                   'CR-166536 A-22', value('in_plane_derived_coning_rad_reason'))
        cp = None if None in (dn, shaft_tip) else float(reported['power_shp']) * 550 * FT_M * LBF_N / (dn * shaft_tip)
        comparison(side, 'CP', reported['cp'], cp, 'printed shaft power / (DN × shaft tip speed)')
        omega = value('rotor_omega_rad_s')
        torque = None if omega is None else float(reported['power_shp']) * 550 / omega
        comparison(side, 'shaft torque (ft·lbf)', reported['torque_ft_lbf'], torque, 'printed shaft power / shaft Ω')
        replayed_crf = (None if dn is None else
                        math.hypot(*(float(reported[key]) * LBF_N for key in ('thrust_lbf', 'h_lbf', 'y_lbf'))) / dn)
        comparison(side, 'C_RF', None, replayed_crf, 'A-38 replay using printed T, H, Y')
    result = dict(density_kg_m3=density, radius_m=independent['rotor_radius_m'], radius_source=radius_source, rows=rows)
    if calculate_shaft_power is not None:
        result['shaft_power'] = evaluate_a31_shaft_power(inputs, independent, flow_at_trim, calculate_shaft_power)
    return result


def report_a31_shaft_power(results):
    print('\nA-31 SHAFT POWER AND TORQUE — PROVISIONAL SECTION 11 COMPARISON')
    print('Inputs include printed axial thrust and steady flap angles treated as mast-axis values.')
    print('TMPE iterates induced inflow and calculates blade drag with the supplied thrust. '
          'The default blade deck uses eight aerodynamic segments (CR-166535 p. I-3).')
    print('Printed shaft power and torque are comparison targets.')
    for side, result in results.items():
        if result['shaft_power_w'] is None:
            print(f"{side.title()} rotor — UNAVAILABLE | {result['reason']}")
            continue
        power_error, torque_error = result['power_error_pct'], result['torque_error_pct']
        power_delta = '' if power_error is None else f' ({power_error:+.2f}%)'
        torque_delta = '' if torque_error is None else f' ({torque_error:+.2f}%)'
        print(f"{side.title()} rotor | {result['shaft_power_shp']:.3f} hp "
              f"({result['shaft_power_w'] / 1000:.3f} kW) vs {result['reference_shp']:g} hp{power_delta} | "
              f"{result['shaft_torque_ft_lbf']:.2f} ft·lbf ({result['shaft_torque_nm']:.2f} N·m) "
              f"vs {result['reference_torque_ft_lbf']:g} ft·lbf{torque_delta}")
        print(f"  Lift/inflow contribution {result['lift_power_w'] / 1000:.3f} kW | "
              f"Profile drag {result['profile_power_w'] / 1000:.3f} kW")
    print('Signed errors are relative to the printed quantities. A-32 equation grouping requires scan confirmation.')
    print('An independent trim prediction requires the coupled axial thrust and steady flap equations.')


def report_xv15_trim_benchmark(aircraft, inputs_type, operating_point_type, in_plane_state_type, calculate_rotor_flow,
                               lateral_mast_tilt_deg, lateral_mast_tilt_source, *, blade_inputs=None,
                               use_report_geometry=False, calculate_shaft_power=None):
    result = evaluate_xv15_trim_benchmark(aircraft, inputs_type, operating_point_type, in_plane_state_type, calculate_rotor_flow,
                                         lateral_mast_tilt_deg, lateral_mast_tilt_source, blade_inputs=blade_inputs,
                                         use_report_geometry=use_report_geometry,
                                         calculate_shaft_power=calculate_shaft_power)
    print(f'XV-15 TRIM BENCHMARK — {TRIM_SOURCE}')
    report_a31_hy_reference()
    radius = '' if result['radius_m'] is None else f"{result['radius_m']:.6g} m"
    cant = 'UNRESOLVED' if lateral_mast_tilt_deg is None else f'{lateral_mast_tilt_deg:g}°'
    print(f"Rotor radius {radius or 'UNRESOLVED'} ({result['radius_source']}) | Lateral mast cant {cant}")
    print(f"The ambient temperature column prints {TRIM['ambient_temp_printed_deg_r']} with a DEG-R label. "
          'The temperature scale is unresolved.')
    print(f"{'Rotor':<6} {'Quantity':<27} {'NASA-reported reference':>23} {'TMPE':>13} {'Delta':>13}  Method")
    for row in result['rows']:
        printed = row['printed'] or ''
        calculated = '' if row['calculated'] is None else format(row['calculated'], '.8g')
        delta = '' if row['difference'] is None else format(row['difference'], '+.5g')
        method = row['method']
        if row['calculated'] is None:
            method += ' (UNRESOLVED)'
            if row['reason']:
                method += ' | ' + row['reason']
        print(f"{row['side']:<6} {row['quantity']:<27} {printed:>23} {calculated:>13} {delta:>13}  {method}")
    if 'shaft_power' in result:
        report_a31_shaft_power(result['shaft_power'])
    print('SOFTWARE COMPARISON — UNVALIDATED: GTRS trim values are reference/benchmark diagnostics; no flight validation is claimed.')

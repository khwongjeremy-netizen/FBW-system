"""Operating-condition-only calculations for custom experimental validation."""

import math


MODEL_CHOICES = ('aircraft_trim', 'isolated_hover', 'resolved_rotor')
POWER_BASES = ('left_rotor_shaft', 'right_rotor_shaft', 'combined_rotor_shaft', 'single_rotor_shaft')
ROTOR_FIELDS = (
    'shaft_omega_rad_s', 'effective_tip_speed_mps', 'q6_n', 'mu', 'total_inflow',
    'induced_inflow', 'inflow_distribution', 'cs2', 'cc1', 'cc3', 'lateral_cyclic_rad',
    'longitudinal_cyclic_rad', 'longitudinal_flap_rad', 'lateral_flap_rad', 'p_hat',
    'q_hat', 'profile_drag_factor', 'coning_rad', 'delta3_tan',
)
AIR_DATA_FIELDS = ('true_airspeed_mps', 'temperature_c', 'static_pressure_pa', 'air_density_kg_m3')
MODEL_CONDITION_FIELDS = {
    'aircraft_trim': (*AIR_DATA_FIELDS, 'mass_kg', 'nacelle_deg', 'flap_deg', 'flaperon_deg', 'height_agl_m',
                      'pitch_deg'),
    'isolated_hover': (*AIR_DATA_FIELDS, 'rotor_rpm', 'thrust_coefficient', 'rotor_thrust_n'),
    'resolved_rotor': (*AIR_DATA_FIELDS, *(f'{side}_{field}' for side in ('left', 'right') for field in ROTOR_FIELDS)),
}
NUMERIC_CONDITION_FIELDS = tuple(dict.fromkeys(field for fields in MODEL_CONDITION_FIELDS.values() for field in fields))

AIR_DATA_SOURCE = 'NACA TR-837, pp. 1–3 | https://ntrs.nasa.gov/citations/19930091914'
HOVER_SOURCE = ('NASA CR-166536, Fig. A1-3 and pp. A-22, A-32, B-16–B-17 | '
                'https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf')
HOVER_EXPERIMENT_SOURCE = 'NASA TM-86833 | https://ntrs.nasa.gov/citations/19860005773'
HOVER_EXPERIMENT_TIP_MACH = (0.60, 0.73)
SHAFT_SOURCE = ('NASA CR-166536, p. A-32, §11 | '
                'https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=100')
DRY_AIR_SOURCE = 'Dry-air ideal gas law, p = ρRT (R = 287.05287 J/(kg·K))'
GAMMA = 1.4
DRY_AIR_R = 287.05287
STANDARD_PRESSURE_PA = 101325.0
STANDARD_TEMPERATURE_K = 288.15
KNOT_MPS = 1852.0 / 3600.0


def finite_number(value):
    try:
        number = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return number if not isinstance(value, bool) and math.isfinite(number) else None


def subsonic_calibrated_airspeed(true_airspeed_mps, static_pressure_pa, temperature_k):
    """Compute ideal CAS from free-stream conditions using NACA TR-837."""
    tas, pressure, temperature = map(finite_number, (true_airspeed_mps, static_pressure_pa, temperature_k))
    if None in (tas, pressure, temperature) or tas < 0 or pressure <= 0 or temperature <= 0:
        raise ValueError('CAS requires nonnegative true airspeed and positive static pressure and temperature.')
    speed_of_sound = math.sqrt(temperature) * math.sqrt(GAMMA * DRY_AIR_R)
    mach = tas / speed_of_sound
    if mach >= 1:
        raise ValueError('True airspeed is outside the subsonic CAS calculation.')
    exponent = GAMMA / (GAMMA - 1)
    factor = (GAMMA - 1) / 2
    impact_pressure = pressure * math.expm1(exponent * math.log1p(factor * mach**2))
    cas_mach = math.sqrt(math.expm1(math.log1p(impact_pressure / STANDARD_PRESSURE_PA) / exponent) / factor)
    if cas_mach >= 1:
        raise ValueError('The equivalent standard sea-level flow is outside the subsonic CAS calculation.')
    sea_level_sound_speed = math.sqrt(GAMMA * DRY_AIR_R * STANDARD_TEMPERATURE_K)
    return cas_mach * sea_level_sound_speed / KNOT_MPS, mach, impact_pressure


def record_state(result, field, value, units, source):
    if finite_number(value) is not None:
        result['states'][field] = dict(value=value, units=units, source=source)


def atmosphere(values, result):
    temperature_c = finite_number(values.get('temperature_c'))
    temperature = temperature_c + 273.15 if temperature_c is not None else None
    if temperature is not None and temperature <= 0:
        temperature = None
    pressure = finite_number(values.get('static_pressure_pa'))
    if pressure is not None and pressure <= 0:
        pressure = None
    density = finite_number(values.get('air_density_kg_m3'))
    if density is not None and density <= 0:
        density = None
    if temperature is not None:
        if values.get('static_pressure_pa') is None and density is not None:
            pressure = finite_number(density * (DRY_AIR_R * temperature))
            if pressure is not None and pressure > 0:
                record_state(result, 'derived_static_pressure', pressure, 'Pa', DRY_AIR_SOURCE)
            else:
                pressure = None
        if values.get('air_density_kg_m3') is None and pressure is not None:
            density = finite_number(pressure / (DRY_AIR_R * temperature))
            if density is not None and density > 0:
                record_state(result, 'derived_air_density', density, 'kg/m³', DRY_AIR_SOURCE)
            else:
                density = None
    return temperature, pressure, density


def calculate_cas(tas, temperature, pressure, result):
    if tas == 0:
        result.update(calibrated_airspeed_kt=0.0, cas_status='CALCULATED')
        record_state(result, 'calibrated_airspeed', 0.0, 'kt', AIR_DATA_SOURCE)
        record_state(result, 'impact_pressure', 0.0, 'Pa', AIR_DATA_SOURCE)
        record_state(result, 'flight_mach', 0.0, '1', AIR_DATA_SOURCE)
        return
    missing = []
    if tas is None or tas < 0:
        missing.append('true_airspeed_mps')
    if temperature is None:
        missing.append('temperature_c')
    if pressure is None:
        missing.append('static_pressure_pa or air_density_kg_m3')
    if missing:
        result['missing_variables'].extend(missing)
        result['blockers']['calibrated_airspeed_kt'] = 'Missing or invalid operating inputs include ' + ', '.join(missing)
        return
    try:
        cas, mach, impact_pressure = subsonic_calibrated_airspeed(tas, pressure, temperature)
    except ValueError as exc:
        result['blockers']['calibrated_airspeed_kt'] = str(exc)
        return
    result.update(calibrated_airspeed_kt=cas, cas_status='CALCULATED')
    record_state(result, 'calibrated_airspeed', cas, 'kt', AIR_DATA_SOURCE)
    record_state(result, 'impact_pressure', impact_pressure, 'Pa', AIR_DATA_SOURCE)
    record_state(result, 'flight_mach', mach, '1', AIR_DATA_SOURCE)


def calculate_hover_power(values, result, temperature, density, stationary, calculate_hover,
                          rotor_diameter_m, watts_per_hp):
    basis = 'single_rotor_shaft'
    for other_basis in POWER_BASES[:-1]:
        result['blockers'][other_basis] = 'The isolated-hover calculation represents one uninstalled rotor.'
    if not stationary:
        result['blockers'][basis] = 'Isolated stationary hover requires zero true airspeed.'
        return

    rpm = finite_number(values.get('rotor_rpm'))
    ct = finite_number(values.get('thrust_coefficient'))
    thrust = finite_number(values.get('rotor_thrust_n'))
    use_thrust = values.get('rotor_thrust_n') is not None
    if use_thrust and values.get('thrust_coefficient') is not None:
        result['blockers'][basis] = 'Supply exactly one of thrust_coefficient and rotor_thrust_n for this rotor.'
        return
    required = {'rotor_rpm': rpm, 'temperature_c': temperature,
                'air_density_kg_m3 or static_pressure_pa': density,
                'rotor_thrust_n' if use_thrust else 'thrust_coefficient or rotor_thrust_n': thrust if use_thrust else ct}
    missing = [field for field, number in required.items() if number is None or number <= 0]
    if missing:
        result['missing_variables'].extend(missing)
        result['blockers'][basis] = 'Missing or invalid operating inputs include ' + ', '.join(missing)
        return

    radius = rotor_diameter_m / 2
    omega = rpm * (math.tau / 60)
    tip_speed = omega * radius
    tip_mach = tip_speed / (math.sqrt(temperature) * math.sqrt(GAMMA * DRY_AIR_R))
    record_state(result, 'shaft_tip_speed', tip_speed, 'm/s', HOVER_SOURCE)
    record_state(result, 'shaft_tip_mach', tip_mach, '1', HOVER_SOURCE)
    thrust_scale = density * math.pi * radius * radius * tip_speed * tip_speed
    power_scale = thrust_scale * tip_speed
    if not math.isfinite(power_scale) or power_scale <= 0:
        result['blockers'][basis] = 'The operating inputs do not yield a finite positive rotor power scale.'
        return
    if use_thrust:
        ct = thrust / thrust_scale
        record_state(result, 'thrust_coefficient', ct, '1', HOVER_SOURCE)

    hover = calculate_hover(ct, tip_mach)
    if hover['status'] != 'CALCULATED':
        result['blockers'][basis] = hover['reason']
        return
    power = hover['cp_predicted'] * power_scale
    torque = power / omega
    if not all(map(math.isfinite, (power, torque))):
        result['blockers'][basis] = 'The operating inputs do not yield finite rotor shaft power and torque.'
        return
    result['shaft_power_hp'][basis] = power / watts_per_hp
    test_mach_min, test_mach_max = HOVER_EXPERIMENT_TIP_MACH
    within_test_mach = test_mach_min <= tip_mach <= test_mach_max
    result['power_status'][basis] = 'CALCULATED' if within_test_mach else 'PROVISIONAL'
    if not within_test_mach:
        result['model_notes'].append(
            f'Isolated-hover shaft tip Mach {tip_mach:.5g} is outside the {test_mach_min:.2f}–{test_mach_max:.2f} '
            f'range of the original-blade hover tests. {HOVER_EXPERIMENT_SOURCE}')
    for field, value, units in (
        ('single_rotor_shaft_power', power, 'W'), ('single_rotor_shaft_torque', torque, 'N·m'),
        ('induced_power', hover['cp_induced'] * power_scale, 'W'),
        ('profile_power', hover['cp_profile'] * power_scale, 'W'),
        ('induced_velocity', hover['induced_inflow_ratio'] * tip_speed, 'm/s'),
        ('induced_inflow_ratio', hover['induced_inflow_ratio'], '1'),
        ('power_coefficient', hover['cp_predicted'], '1'),
        ('blade_drag_coefficient', hover['blade_drag_coefficient'], '1'),
        ('solidity', hover['solidity'], '1'),
    ):
        record_state(result, field, value, units, HOVER_SOURCE)


def calculate_resolved_power(values, result, calculate_shaft_power):
    for side in ('left', 'right'):
        basis = f'{side}_rotor_shaft'
        args = {field: finite_number(values.get(f'{side}_{field}')) for field in ROTOR_FIELDS}
        mandatory = list(ROTOR_FIELDS[:-2])
        if args['q_hat'] not in (None, 0) and args['mu'] not in (None, 0):
            mandatory.append('coning_rad')
        if any(args[rate] not in (None, 0) for rate in ('p_hat', 'q_hat')):
            mandatory.append('delta3_tan')
        invalid_scales = tuple(field for field in ('shaft_omega_rad_s', 'effective_tip_speed_mps', 'q6_n')
                               if args[field] is not None and args[field] <= 0)
        invalid_ratios = tuple(field for field in ('mu', 'profile_drag_factor')
                               if args[field] is not None and args[field] < 0)
        result['missing_variables'].extend(f'{side}_{field}' for field in mandatory
                                           if args[field] is None or field in (*invalid_scales, *invalid_ratios))
        power = calculate_shaft_power(**args)
        result['shaft_power_hp'][basis] = power['shaft_power_shp']
        result['power_status'][basis] = power['status']
        if power['reason']:
            result['blockers'][basis] = power['reason']
        for field, units in (('shaft_power_w', 'W'), ('shaft_torque_nm', 'N·m'),
                             ('lift_power_w', 'W'), ('profile_power_w', 'W')):
            record_state(result, f'{side}_{field}', power[field], units, SHAFT_SOURCE)

    left = result['shaft_power_hp']['left_rotor_shaft']
    right = result['shaft_power_hp']['right_rotor_shaft']
    if None not in (left, right) and math.isfinite(left + right):
        result['shaft_power_hp']['combined_rotor_shaft'] = left + right
        result['power_status']['combined_rotor_shaft'] = 'PROVISIONAL'
    else:
        result['blockers']['combined_rotor_shaft'] = 'Combined shaft horsepower requires finite results for both rotors.'
    result['blockers']['single_rotor_shaft'] = 'Use the shaft power for the applicable left or right rotor.'


def predict_condition(values, *, calculate_hover, calculate_shaft_power, hover_rotor_diameter_m, watts_per_hp):
    """Return calculations and blockers for one condition without experimental references."""
    model = values.get('model') or 'aircraft_trim'
    if model not in MODEL_CHOICES:
        raise ValueError(f'Unknown validation model {model!r}')
    result = dict(calibrated_airspeed_kt=None, cas_status='UNAVAILABLE', power_model=model,
                  shaft_power_hp=dict.fromkeys(POWER_BASES), power_status=dict.fromkeys(POWER_BASES, 'UNAVAILABLE'),
                  missing_variables=[], blockers={}, states={}, model_notes=[],
                  model_sources={'calibrated_airspeed': AIR_DATA_SOURCE})
    temperature, pressure, density = atmosphere(values, result)
    raw_tas = values.get('true_airspeed_mps')
    true_airspeed = 0.0 if raw_tas is None and model == 'isolated_hover' else finite_number(raw_tas)
    calculate_cas(true_airspeed, temperature, pressure, result)
    if model == 'isolated_hover':
        result['model_sources']['rotor_power'] = HOVER_SOURCE
        result['model_sources']['isolated_hover_test_coverage'] = HOVER_EXPERIMENT_SOURCE
        calculate_hover_power(values, result, temperature, density, true_airspeed == 0, calculate_hover,
                              hover_rotor_diameter_m, watts_per_hp)
    elif model == 'resolved_rotor':
        result['model_sources']['rotor_power'] = SHAFT_SOURCE
        result['model_notes'].append('A-32 shaft power is provisional and conditional on the supplied rotor states.')
        calculate_resolved_power(values, result, calculate_shaft_power)
    else:
        reason = ('Aircraft trim is unavailable. Installed rotor thrust, cyclic, collective, inflow and flapping, '
                  'rotor-wake and airframe loads, and the operating CG force and moment balance are unresolved.')
        result['blockers'].update(dict.fromkeys(POWER_BASES, reason))
        result['missing_variables'].extend(('trimmed_rotor_controls', 'trimmed_rotor_thrust_inflow_and_flapping',
                                            'installed_airframe_and_rotor_wake_loads', 'operating_cg_and_loads'))
    result['missing_variables'] = list(dict.fromkeys(result['missing_variables']))
    return result

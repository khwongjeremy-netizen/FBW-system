"""Validation and condition matching for optional hand-calculated H/Y inputs."""

import json
import math
from pathlib import Path


CONDITION_VECTORS = {'body_velocity_mps': 3, 'body_rates_rad_s': 3, 'mast_angles_deg': 2}
CONDITION_SCALARS = {'air_density_kg_m3', 'temperature_c', 'height_agl_m', 'altitude_msl_m',
                     'mass_kg', 'flap_deg', 'flaperon_deg'}
REQUIRED_CONDITION = (*CONDITION_VECTORS, 'air_density_kg_m3', 'temperature_c')
OPERATING_INPUTS = {
    'lift_slope_per_rad', 'cs0', 'cs1', 'cs2', 'cc1', 'cc2', 'profile_drag_factor',
    'induced_inflow', 'inflow_distribution', 'coning_rad', 'longitudinal_flap_rad',
    'lateral_flap_rad', 'lateral_cyclic_mast_rad', 'longitudinal_cyclic_mast_rad',
    'root_collective_rad', 'h_inflow_c1_per_rotor', 'ground_effect_factor',
    'washout', 'side_by_side_factor', 'tandem_factor', 'flapping_step_s',
    'hub_height_agl_m', 'flapping_spring_nm_per_rad',
}
FLAPPING_VECTORS = {'flapping_c_matrix': 4, 'flapping_a_matrix': 4, 'flapping_forcing_nm': 2,
                    'flapping_prior_rad': 2}
FIXED_BLADE_INPUTS = {f'twist_terms_n{power}' for power in range(4)} | {
    'tip_loss_factor', 'inflow_distribution_coefficients', 'twist_stations',
    'rotor_center_pitch_rad', 'zero_lift_angle_rad',
}
C1_CONDITION_INPUTS = ('induced_inflow', 'lateral_cyclic_mast_rad', 'longitudinal_cyclic_mast_rad')
PITCH_TERMS = ('cs0', 'cs1', 'cs2', 'cc1', 'cc2')


def checked_object(value, label, *, required=(), optional=()):
    if not isinstance(value, dict):
        raise ValueError(f'{label} must be a JSON object')
    for key in required:
        if key not in value:
            raise ValueError(f'Missing {label}.{key}')
    for key in value:
        if key not in required and key not in optional:
            raise ValueError(f'Unknown {label}.{key}')
    return value


def checked_number(value, label, *, minimum=None, maximum=None, positive=False):
    if isinstance(value, bool) or not isinstance(value, (float, int)):
        raise ValueError(f'{label} must be a finite number in the documented units')
    try:
        finite = math.isfinite(value)
    except OverflowError:
        finite = False
    if not finite:
        raise ValueError(f'{label} must be a finite number in the documented units')
    if positive and value <= 0 or minimum is not None and value < minimum:
        raise ValueError(f'{label} must be positive' if positive else f'{label} must be at least {minimum:g}')
    if maximum is not None and value > maximum:
        raise ValueError(f'{label} must be at most {maximum:g}')
    return value


def checked_vector(value, label, size, **bounds):
    if not isinstance(value, list) or len(value) != size:
        raise ValueError(f'{label} must be a {size}-number JSON array in the documented order')
    return tuple(checked_number(item, f'{label}[{index}]', **bounds) for index, item in enumerate(value))


def load_hy_reference(path):
    """Read one explicit reference point. Units are fixed by the field names."""
    path = Path(path)
    with path.open(encoding='utf-8') as stream:
        config = checked_object(json.load(stream), 'H/Y input', required=('source', 'condition', 'rotors'))
    source = config['source']
    if not isinstance(source, str) or not source.strip():
        raise ValueError('H/Y input.source must identify the worksheet, report or calculation')
    condition = checked_object(config['condition'], 'condition', required=REQUIRED_CONDITION,
                               optional=CONDITION_SCALARS)
    for key, value in condition.items():
        label = f'condition.{key}'
        if key in CONDITION_VECTORS:
            bounds = {'minimum': 0, 'maximum': 90} if key == 'mast_angles_deg' else {}
            condition[key] = checked_vector(value, label, CONDITION_VECTORS[key], **bounds)
        else:
            condition[key] = checked_number(value, label, positive=key in ('air_density_kg_m3', 'mass_kg'),
                                            minimum=0 if key == 'height_agl_m' else None)
            if key == 'temperature_c' and value <= -273.15:
                raise ValueError(f'{label} must be above absolute zero')
    rotors = checked_object(config['rotors'], 'rotors', optional=('left', 'right'))
    if not rotors:
        raise ValueError('rotors must contain left, right or both')
    for side, values in rotors.items():
        label = f'rotors.{side}'
        checked_object(values, label, required=('rpm', 'thrust_n'), optional=('operating', 'blade_configuration'))
        checked_number(values['rpm'], f'{label}.rpm', positive=True)
        checked_number(values['thrust_n'], f'{label}.thrust_n', minimum=0)
        operating = checked_object(values.get('operating', {}), f'{label}.operating',
                                   optional=OPERATING_INPUTS | FLAPPING_VECTORS.keys())
        for key, value in operating.items():
            item_label = f'{label}.operating.{key}'
            if key in FLAPPING_VECTORS:
                operating[key] = checked_vector(value, item_label, FLAPPING_VECTORS[key])
            else:
                checked_number(value, item_label, positive=key in ('lift_slope_per_rad', 'flapping_step_s'),
                               minimum=0 if key in ('profile_drag_factor', 'hub_height_agl_m',
                                                   'flapping_spring_nm_per_rad') else None)
        if 'h_inflow_c1_per_rotor' in operating:
            for key in C1_CONDITION_INPUTS:
                if key not in operating:
                    raise ValueError(f'Missing {label}.operating.{key} for the C₁R/L reference condition')
            if 'root_collective_rad' not in operating and not all(key in operating for key in PITCH_TERMS):
                raise ValueError(f'{label}.operating requires root_collective_rad or all of CS0, CS1, CS2, CC1 and CC2 for C₁R/L')
        blade = checked_object(values.get('blade_configuration', {}), f'{label}.blade_configuration',
                               optional=FIXED_BLADE_INPUTS)
        for key, value in blade.items():
            item_label = f'{label}.blade_configuration.{key}'
            if key == 'twist_stations':
                if not isinstance(value, list) or len(value) < 2:
                    raise ValueError(f'{item_label} requires at least two [r/R, pitch_rad] pairs')
                stations = tuple(checked_vector(pair, f'{item_label}[{index}]', 2)
                                 for index, pair in enumerate(value))
                if stations[0][0] != 1 or any(not 0 <= inner[0] < outer[0]
                                              for outer, inner in zip(stations, stations[1:])):
                    raise ValueError(f'{item_label} must descend from r/R = 1 to the aerodynamic cutout')
                blade[key] = stations
            elif key in ('tip_loss_factor', 'rotor_center_pitch_rad', 'zero_lift_angle_rad'):
                checked_number(value, item_label, positive=key == 'tip_loss_factor')
            else:
                blade[key] = checked_vector(value, item_label, 5 if key == 'inflow_distribution_coefficients' else 4)
        coefficients = blade.get('inflow_distribution_coefficients')
        if coefficients is not None and not 0 <= coefficients[0] <= coefficients[1]:
            raise ValueError(f'{label}.blade_configuration requires 0 <= MUL0 <= MUH1')
    return dict(source=source.strip(), path=str(path), condition=condition, rotors=rotors)


def matches_reference(actual, expected):
    """Compare values at the documented 1e-6 absolute/relative numeric tolerance."""
    if isinstance(expected, tuple):
        return (isinstance(actual, (tuple, list)) and len(actual) == len(expected)
                and all(matches_reference(value, target) for value, target in zip(actual, expected)))
    if isinstance(actual, bool) or not isinstance(actual, (float, int)):
        return False
    return math.isclose(actual, expected, rel_tol=1e-6, abs_tol=1e-6)

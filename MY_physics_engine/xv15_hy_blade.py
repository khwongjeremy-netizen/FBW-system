"""Blade data and twist integration for the CR-166536 rotor calculations."""

import cmath
import csv
import json
import math
from functools import lru_cache
from pathlib import Path


_DATA_PATH = Path(__file__).with_name('data(v.2)') / 'xv15_hy_blade.csv'
_BLADE_STATE_FIELDS = (
    'blade_lift_a0', 'blade_lift_a1', 'blade_lift_a2',
    'blade_drag_delta0', 'blade_drag_delta1_per_rad', 'blade_drag_delta2_per_rad2',
    'cdmax', 'cdalph', 'cdlim', 'cdmach', 'cdfact', 'tip_loss_factor', 'tw34_rad',
    'rotor_center_pitch_rad', 'zero_lift_angle_rad', 'blade_flapping_inertia_kg_m2',
    'coning_hub_spring_nm_per_rad', 'flapping_spring_nm_per_rad', 'precone_rad',
)


@lru_cache(maxsize=1)
def _reported_blade_rows():
    with _DATA_PATH.open(encoding='utf-8', newline='') as file:
        return {row['field']: row for row in csv.DictReader(file) if row['data_status'] == 'reported'}


def xv15_hy_geometric_twist_stations():
    """Return all B-16 geometric stations as immutable (r/R, pitch_rad) pairs."""
    row = _reported_blade_rows()['twist_stations']
    return tuple(tuple(pair) for pair in json.loads(row['calculated_si_value']))


def xv15_hy_blade_inputs():
    """Return report-backed blade state keyword arguments and field provenance."""
    values = {}
    sources = []
    rows = _reported_blade_rows()
    for field in _BLADE_STATE_FIELDS:
        row = rows[field]
        values[field] = float(row['calculated_si_value'] or row['reported_value'])
        source = f"{row['report']} p. {row['printed_page']} ({row['report_symbol']})"
        if field == 'blade_lift_a2':
            values[field] = abs(values[field])
            source += ' | magnitude for subtraction in the A-20 polynomial'
        if field == 'zero_lift_angle_rad':
            # The XV-15 deck lists the correction magnitude. A-15 uses
            # signed incidence, as checked with CR-166535 Figure 5-1.
            values[field] = -abs(values[field])
            source += ' | signed incidence for A-15, checked against CR-166535 Figure 5-1'
        sources.append((field, source))
    return values, tuple(sources)


def xv15_hub_geometry_inputs():
    """Return the reported hover CG, right shaft pivot, and mast length in metres."""
    rows = _reported_blade_rows()
    pivot_station, pivot_butt, pivot_waterline, cg_station, cg_waterline, mast_length = (
        float(rows[field]['calculated_si_value']) for field in (
            'pivot_station', 'pivot_butt_line', 'pivot_waterline',
            'hover_cg_station', 'hover_cg_waterline', 'mast_length'))
    return (cg_station, 0.0, cg_waterline), (pivot_station, pivot_butt, pivot_waterline), mast_length


def _normalized_moments(phase_change):
    """Integrate u^n exp(i * phase_change * u) over 0 <= u <= 1, n=0..3."""
    z = 1j * phase_change
    if abs(z) < 1.0:
        # The convergent series avoids division by the twist rate near zero.
        moments = [0j] * 4
        term = 1.0
        for k in range(18):
            for n in range(4):
                moments[n] += term / (n + k + 1)
            term *= z / (k + 1)
        return moments

    endpoint = cmath.exp(z)
    moments = [(endpoint - 1) / z]
    for n in range(1, 4):
        moments.append((endpoint - n * moments[-1]) / z)
    return moments


def calculate_blade_twist_terms(twist_stations, rotor_center_pitch_rad, zero_lift_angle_rad):
    """Return TW1–TW4 tuples for orders 0–3 using CR-166536 A-14–A-15.

    Supply (r/R, pitch_rad) pairs from the tip to the aerodynamic cutout.
    Each adjacent pair represents one linear blade segment. The rotor-center
    pitch uses the station pitch datum. Supply the signed angle of attack
    at zero lift (negative for the XV-15 blade).
    """
    stations = tuple(twist_stations)
    if len(stations) < 2 or stations[0][0] != 1:
        raise ValueError('Supply twist stations from r/R = 1 to the aerodynamic cutout')
    if not all(math.isfinite(value) for value in (rotor_center_pitch_rad, zero_lift_angle_rad)):
        raise ValueError('Rotor-center pitch and zero-lift angle must be finite')
    if not all(0 <= radius <= 1 and math.isfinite(pitch) for radius, pitch in stations):
        raise ValueError('Twist stations require r/R in [0, 1] and a finite pitch angle')

    reference_pitch = rotor_center_pitch_rad + zero_lift_angle_rad
    components = [[0.0] * 4 for _ in range(4)]
    for (outer_radius, outer_pitch), (inner_radius, inner_pitch) in zip(stations, stations[1:]):
        span = outer_radius - inner_radius
        if span <= 0:
            raise ValueError('Twist station radii must strictly decrease from tip to cutout')
        phase_change = outer_pitch - inner_pitch
        slope = phase_change / span
        phase_offset = inner_pitch - reference_pitch - inner_radius * slope
        cos_offset, sin_offset = math.cos(phase_offset), math.sin(phase_offset)
        local_moments = _normalized_moments(phase_change)
        inner_phase = cmath.exp(1j * slope * inner_radius)

        for n, terms in enumerate(components):
            # A-14 K_C and K_S are the real and imaginary parts of this integral.
            moment = span * inner_phase * sum(
                math.comb(n, k) * inner_radius ** (n - k) * span ** k * local_moments[k]
                for k in range(n + 1)
            )
            terms[0] += moment.real * cos_offset
            terms[1] += moment.real * sin_offset
            terms[2] += moment.imag * sin_offset
            terms[3] += moment.imag * cos_offset

    return {f'twist_terms_n{n}': tuple(terms) for n, terms in enumerate(components)}

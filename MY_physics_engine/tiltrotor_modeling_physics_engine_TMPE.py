# ============================================================
# TMPE — Tiltrotor Modeling Physics Engine
# Educational XV-15 prototype for integrated takeoff, conversion and forward flight.
# Loads combine cited equations and tables with labeled software-test assumptions.
# ============================================================

# ============================================================
# QUICK WORD BANK
# ============================================================
# air_world  : Aircraft velocity relative to air, in north/east/down axes.
# body_alpha : Angle of attack relative to the aircraft body (radians).
# alpha      : Wing angle of attack, including mounting incidence.
# flow       : Dictionary of airflow vectors, angles and their status.
# aero       : Dictionary of force availability and force results.
# diagnostics: Parameter records containing values, sources and load status.
# displayed  : Rounded text; calculations keep full precision.
# None       : Unknown or unavailable; never a substitute for zero.
#
# Detailed variable word bank is at the bottom of this file.
# Physics reference: ../docs/TMPE_REFERENCE.md
# Debugging guide: ../docs/TMPE_DEBUGGING.md
# ============================================================

from pathlib import Path
import argparse
from bisect import bisect_left
from collections.abc import Callable
from copy import copy
import csv
import runpy
import sys
import tempfile
import json
import xml.etree.ElementTree as ET
import math
from dataclasses import dataclass, replace
from functools import partial

PROJECT_DIR = Path(__file__).resolve().parent
DATA_DIR = PROJECT_DIR / "data(v.2)"
XV15_AIRFRAME = runpy.run_path(str(PROJECT_DIR / 'xv15_airframe.py'))
calculate_airframe_loads = XV15_AIRFRAME['calculate_airframe_loads']
integrated_wing_loads = XV15_AIRFRAME['integrated_wing_loads']
XV15_TRIM_PITCH = runpy.run_path(str(PROJECT_DIR / 'xv15_transition_trim_pitch.py'))
XV15_TRIM_BENCHMARK = runpy.run_path(str(PROJECT_DIR / 'xv15_trim_benchmark.py'))
XV15_HY_INPUTS = runpy.run_path(str(PROJECT_DIR / 'xv15_hy_inputs.py'))
XV15_HY_BLADE = runpy.run_path(str(PROJECT_DIR / 'xv15_hy_blade.py'))
XV15_HY_INFLOW = runpy.run_path(str(PROJECT_DIR / 'xv15_hy_inflow.py'))
VALIDATION_PHYSICS = runpy.run_path(str(PROJECT_DIR / 'tmpe_validation_prediction.py'))
calculate_xv15_induced_inflow = XV15_HY_INFLOW['calculate_xv15_induced_inflow']
rotor_input_number = XV15_HY_INFLOW['rotor_input_number']
G = 9.80665
ROTOR_DIAMETER_XML_PATH = 'proprotor_and_drive_system/rotor_diameter'
HOVER_RPM_XML_PATH = "proprotor_and_drive_system/design_rotor_speed[@mode='hover']"
ROTOR_DELTA3_XML_PATH = 'proprotor_and_drive_system/pitch_flap_coupling_angle'
ROTOR_PRECONE_XML_PATH = 'proprotor_and_drive_system/hub_precone_angle'
HELD_HOVER_RPM_STATUS = 'XML-SOURCED / HELD FIXED'
SOUND_SPEED_SOURCE = 'NASA Glenn Speed of Sound: https://www.grc.nasa.gov/www/BGH/snddrv.html'



def fetchvalue(filename, name):
    file_path = DATA_DIR / filename
    root = ET.parse(file_path).getroot()

    for element in root.iter():
        if element.get("name") == name:
            if element.text is None or not element.text.strip():
                raise ValueError(f"XML value '{name}' is empty.")
            return float(element.text.strip())

    raise ValueError(f"XML parameter '{name}' was not found in {filename}.")


def fetchpara(filename, tag_path, attribute=None):
    file_path = DATA_DIR / filename
    root = ET.parse(file_path).getroot()
    element = root.find(tag_path)

    if element is None:
        raise ValueError(f"XML tag '{tag_path}' was not found in {filename}.")

    value = element.get(attribute) if attribute is not None else element.text
    if value is None or not value.strip():
        raise ValueError(f"No value found at '{tag_path}' in {filename}.")

    value = value.strip()
    try:
        return float(value)
    except ValueError:
        return value


def try_load(loader, *args):
    try:
        return loader(*args)
    except (OSError, ET.ParseError, ValueError) as error:
        print(f"[DATA WARNING] Could not load {args}: {error}")
        return None



def load_geometry_recovery():
    """Load supplied geometry with per-item citations, without promoting claims to verified data."""
    root = ET.parse(DATA_DIR / 'geometry.xml').getroot()
    section = root.find('notebooklm_geometry_recovery')
    if section is None:
        raise ValueError('NotebookLM geometry recovery section is missing.')
    return {node.attrib['name']: dict(node.attrib, value=node.text)
            for node in section.findall('item')}


def recovery_length_ft(items, name):
    """Convert a cited length to feet; reject unknown units and invalid numbers."""
    item = items[name]
    factors = {'in': 1 / 12, 'ft': 1.0, 'm': 1 / 0.3048}
    if item['unit'] not in factors:
        raise ValueError(f"Unsupported length unit: {item['unit']}")
    value = float(item['value'])
    if not math.isfinite(value):
        raise ValueError(f'Nonfinite geometry value: {name}')
    return value * factors[item['unit']]


def load_parameter(records, name, filename, path, unit, meaning, *, used=False, text=False):
    """Read one value and keep its source and failure in the shared load ledger."""
    row = dict(name=name, meaning=meaning, file=filename, path=path, value=None,
               unit=unit, status='MISSING', reason='', used=used, citation={})
    records[name] = row
    try:
        root = ET.parse(DATA_DIR / filename).getroot()
        element_path, separator, attribute = path.partition('/@')
        node = root.find(element_path)
        if node is None:
            raise KeyError(f'XML element not found: {element_path}')
        # Metadata may be inherited from a containing section.
        def inherit(current, parents):
            combined = dict(parents, **current.attrib)
            if current is node:
                return combined
            for child in current:
                found = inherit(child, combined)
                if found is not None:
                    return found
            return None
        metadata = inherit(root, {})
        row['citation'] = {key: metadata[key] for key in
                           ('source', 'location', 'url', 'provenance', 'citation_status') if key in metadata}
        source_unit = node.get(f'{attribute}_unit') if separator else node.get('unit')
        source_unit = source_unit or ('1' if unit == '1' else None)
        row['source_unit'] = source_unit
        raw = node.get(attribute) if separator else node.text
        if raw is None:
            raise KeyError(f'XML value/attribute missing at {path}')
        if not raw.strip():
            raise ValueError(f'Empty XML value at {path}')
        if text:
            value = raw.strip()
        else:
            value = float(raw)
            if not math.isfinite(value):
                raise ValueError('Numeric value must be finite')
            if source_unit != unit:
                lengths = {'in': 1 / 12, 'ft': 1.0, 'm': 1 / .3048}
                if source_unit in lengths and unit in lengths:
                    value *= lengths[source_unit] / lengths[unit]
                else:
                    raise ValueError(f'Expected unit {unit}; found {source_unit!r}')
        row['value'] = value
        supplied = 'unverified' in metadata.get('status', '').lower()
        row['status'] = 'UNVERIFIED' if supplied else 'LOADED'
        row['reason'] = ('Existing data marked unverified in XML.' if supplied else
                         'Loaded successfully; LOADED does not assert independent verification.')
        return value
    except (FileNotFoundError, KeyError) as error:
        row.update(status='MISSING', reason=str(error))
    except (OSError, ET.ParseError, ValueError, TypeError) as error:
        row.update(status='INVALID', reason=f'{type(error).__name__}: {error}')
    return None


def load_recovery_items(records):
    """Keep citations and isolate malformed recovery items from other parameters."""
    path = 'notebooklm_geometry_recovery'
    try:
        items = load_geometry_recovery()
    except (OSError, ET.ParseError, ValueError, KeyError) as error:
        records['geometry_recovery'] = dict(name='geometry_recovery', meaning='Supplied geometry collection',
            file='geometry.xml', path=path, value=None, unit='mixed', used=False,
            status='MISSING' if isinstance(error, (FileNotFoundError, KeyError)) or 'section is missing' in str(error) else 'INVALID',
            reason=f'{type(error).__name__}: {error}')
        return None
    records['geometry_recovery'] = dict(name='geometry_recovery', meaning='Supplied geometry collection',
        file='geometry.xml', path=path, value=f'{len(items)} items', unit='mixed', used=False,
        status='UNVERIFIED', reason='Collection loaded; see individual item validation and citations.')
    for name, item in items.items():
        unit = item.get('unit', '')
        item_path = f"{path}/item[@name='{name}']"
        value = load_parameter(records, f'geometry_recovery.{name}', 'geometry.xml',
                               item_path, unit, item.get('definition', name), text=unit == 'text')
        if value is not None:
            item['value'] = value
    return items


def physics_diagnostics(flow, aero):
    """Classify existing runtime results without changing or recomputing physics."""
    force = aero['force_body_n']
    condition = flow_condition(flow)
    unsupported = condition in ('Reverse flow', 'Near-normal flow', 'Spanwise flow')
    return {
        'Airspeed': ('CALCULATED', format_quantity(flow['speed'], 'm/s')),
        'Wing AoA': ('CALCULATED' if flow['alpha'] is not None else 'UNAVAILABLE',
                     angle_text(flow['alpha']) if flow['alpha'] is not None else flow['status']),
        'CL coefficient': ('UNAVAILABLE', 'No supported CL model available; approximate XML descriptors are not lookup arrays.'),
        'Wing freestream force': ('CALCULATED' if force is not None else 'UNSUPPORTED' if unsupported else 'UNAVAILABLE', aero['status']),
        'Wing lift': ('CALCULATED' if force == (0.0, 0.0, 0.0) else 'UNSUPPORTED' if unsupported else 'UNAVAILABLE',
                      '0.00 N; zero freestream only, rotor wash excluded.' if force == (0.0, 0.0, 0.0) else aero['status']),
        'Rotor thrust': ('NOT IMPLEMENTED', 'Supported XV-15 performance map missing; see primary takeoff diagnostics.'),
    }


def report_diagnostics(aircraft, flow, aero, takeoff_result=None):
    print('\nTMPE :: DIAGNOSTIC REPORT\nAIRCRAFT DATA')
    for name, row in aircraft.diagnostics.items():
        print(f"  {name}: {row['status']} | {row['meaning']}")
        print(f"    Source: {row['file']} :: {row['path']}")
        print(f"    Value: {row['value']!r} {row['unit']} | "
              f"{'used in live physics' if row['used'] else 'not used in live physics'}")
        if row.get('source_unit') != row['unit'] and 'source_unit' in row:
            print(f"    XML unit: {row['source_unit']!r}")
        print(f"    {row['reason']}")
        if row.get('dependencies'):
            print('    Inputs: ' + ', '.join(row['dependencies']))
        if row.get('citation'):
            print('    Citation')
            for key, value in row['citation'].items():
                print(f'      • {key} = {value}')
    results = physics_diagnostics(flow, aero)
    if takeoff_result is not None and takeoff_result.get('rotor_model') in ('prototype-fixed-ct', 'prototype-collective'):
        ready = all(takeoff_result[side]['value'] is not None for side in ('left', 'right'))
        results['Rotor thrust'] = ('CALCULATED' if ready else 'UNAVAILABLE', takeoff_result['rotor_model'] + '; see primary rotor results and assumptions')
    print('\nPHYSICS')
    for name, (status, reason) in results.items():
        print(f'  {name}: {status} — {reason}')
    print('\nBLOCKERS')
    for name, (status, reason) in results.items():
        if status != 'CALCULATED':
            print(f'  {name}')
            print_report_bullets(report_blocker_items(reason), indent='    ')
    if flow['wing'] is None:
        row = aircraft.diagnostics['wing_incidence_deg']
        print(f"  Wing AoA input: {row['file']} :: {row['path']} — {row['reason']}")


class Aircraft:
    """Selected XV-15 parameters loaded from XML."""

    def __init__(self):
        self.diagnostics = {}
        # name, XML file/path, expected unit, meaning, used in live physics
        specs = (
            ('design_gross', 'mass.xml', ".//*[@name='design_gross']", 'lb', 'Selected design-gross takeoff weight', True),
            ('wing_span_ft', 'geometry.xml', 'geometry/wing/span', 'ft', 'Wing span', False),
            ('wing_area_ft2', 'geometry.xml', 'geometry/wing/area', 'ft^2', 'Wing reference area', False),
            ('wing_chord_ft', 'geometry.xml', 'geometry/wing/chord', 'ft', 'Wing chord', False),
            ('wing_aspect_ratio', 'geometry.xml', 'geometry/wing/aspect_ratio', '1', 'Wing aspect ratio', False),
            ('wing_incidence_deg', 'geometry.xml', 'geometry/wing/incidence', 'deg', 'Wing mounting incidence', True),
            ('fuselage_length_ft', 'geometry.xml', 'geometry/fuselage/@length', 'ft', 'Fuselage length', False),
            ('rotor_diameter_ft', 'rotor.xml', ROTOR_DIAMETER_XML_PATH, 'ft', 'Rotor diameter', False),
            ('rotor_blades_per_hub', 'rotor.xml', 'proprotor_and_drive_system/rotor_blades_per_hub', '1', 'Blades per hub', False),
        )
        for name, filename, path, unit, meaning, used in specs:
            value = load_parameter(self.diagnostics, name, filename, path, unit, meaning, used=used)
            setattr(self, name, value)
        for name, filename, path, unit, meaning in (
            ('prototype_thrust_coefficient', 'rotor.xml', 'proprotor_and_drive_system/prototype_thrust_model/thrust_coefficient', '1', 'Derived illustrative hover-equilibrium CT assumption; not verified XV-15 data'),
            ('engine_takeoff_shp', 'engine.xml', "engine_data/power_rating[@name='takeoff']", 'SHP', 'Per-engine rated takeoff power; not mast power'),
            ('hover_rotor_rpm', 'rotor.xml', HOVER_RPM_XML_PATH, 'rpm', 'Design hover rotor speed accepted as a fixed model input'),
            ('transmission_efficiency', 'relationships.xml', "reported_relationships/relationship[@name='transmission_efficiency']/efficiency", '1', 'Reported mast/engine power ratio; conditional applicability'),
            ('engine_count', 'aircraft.xml', 'aircraft_overview/engine_count', '1', 'Installed engine count'),
            ('rotor_disk_area_ft2', 'rotor.xml', 'proprotor_and_drive_system/rotor_disc_area_per_rotor', 'ft^2', 'Per-rotor disk area'),
            ('blade_chord_ft', 'rotor.xml', 'proprotor_and_drive_system/blade_chord', 'ft', 'Blade chord converted from inches'),
            ('rotor_delta3_deg', 'rotor.xml', ROTOR_DELTA3_XML_PATH, 'deg', 'Signed pitch-flap coupling angle delta3'),
            ('rotor_precone_deg', 'rotor.xml', ROTOR_PRECONE_XML_PATH, 'deg', 'Built-in hub precone angle'),
            ('hover_download_fraction', 'rotor.xml', 'proprotor_and_drive_system/wing_download/fraction', '1', 'Provisional OGE hover download fraction'),
            ('hover_drive_engine_limit_shp', 'rotor.xml', 'proprotor_and_drive_system/hover_takeoff_drive_limits/engine_power_limit', 'SHP', 'Per-side installed takeoff engine power reference'),
        ):
            setattr(self, name, load_parameter(self.diagnostics, name, filename, path, unit, meaning))
        self.nacelle_angle_deg = load_parameter(self.diagnostics, 'nacelle_angle_deg',
            'aircraft.xml', 'helicopter_configuration/nacelle_angle', 'deg',
            'Helicopter nacelle angle; 0 forward / 90 vertical', used=True)
        self.transmission_relationship = load_parameter(self.diagnostics, 'transmission_relationship',
            'relationships.xml', "reported_relationships/relationship[@name='transmission_efficiency']/equation",
            'text', 'Reported efficiency relationship; applicability not established', text=True)
        if self.design_gross is not None and self.design_gross <= 0:
            self.design_gross = None
            self.diagnostics['design_gross'].update(value=None, status='INVALID', reason='Selected gross weight must be positive.')
        self.geometry_recovery = load_recovery_items(self.diagnostics)
        self.rotor_hub_positions_frame = 'aircraft datum FS/BL/WL, ft; aft/right/up'
        self.rotor_hub_positions = self._recovered_group('rotor_hub_positions', {
            side: [f'hub_{side}_{axis}_in' for axis in ('fs', 'bl', 'wl')]
            for side in ('left', 'right')})
        self.fuselage_width_range_ft = self._recovered_group('fuselage_width_range_ft',
            ['fuselage_exterior_width_min_ft', 'fuselage_exterior_width_max_ft'])
        for name, item in (
            ('fuselage_height_ft', 'fuselage_exterior_depth_ft'),
            ('fuselage_interior_width_ft', 'fuselage_interior_max_width_ft'),
            ('rotor_radius_ft', 'rotor_radius_ft'),
        ):
            setattr(self, name, self._recovered_group(name, [item], scalar=True))
        self.fuselage_width_ft = None
        self.isolated_nacelle_polars = None
        for name, filename, path, meaning, reason in (
            ('fuselage_width_ft', 'geometry.xml', 'notebooklm_geometry_recovery',
             'Single exterior width', 'Intentionally None: only a 5.0–5.2 ft range was supplied.'),
            ('isolated_nacelle_polars', 'aerodynamics.xml', 'aerodynamics/wing_pylon_coefficients/numerical_lookup_arrays',
             'Isolated nacelle aerodynamic polars', 'Intentionally None: supported numerical coefficient arrays are not supplied.'),
        ):
            self.diagnostics[name] = dict(name=name, meaning=meaning, file=filename, path=path,
                value=None, unit='ft' if name == 'fuselage_width_ft' else '1',
                status='MISSING', reason=reason, used=False)

    def _recovered_group(self, name, keys, scalar=False):
        """Only build a derived field when every cited input loaded successfully."""
        flat = [key for group in keys.values() for key in group] if isinstance(keys, dict) else keys
        dependencies = [f'geometry_recovery.{key}' for key in flat]
        for key, dependency in zip(flat, dependencies):
            if dependency not in self.diagnostics:
                load_parameter(self.diagnostics, dependency, 'geometry.xml',
                    f"notebooklm_geometry_recovery/item[@name='{key}']", 'ft',
                    key.replace('_', ' '))
            elif self.diagnostics[dependency]['value'] is not None:
                try:
                    recovery_length_ft(self.geometry_recovery, key)
                except (KeyError, ValueError, TypeError) as error:
                    self.diagnostics[dependency].update(value=None, status='INVALID',
                        reason=f'{type(error).__name__}: {error}')
        failures = [key for key in dependencies
                    if key not in self.diagnostics or self.diagnostics[key]['value'] is None]
        value = None
        if not failures:
            def lengths(group):
                return tuple(recovery_length_ft(self.geometry_recovery, key) for key in group)
            value = {side: lengths(group) for side, group in keys.items()} if isinstance(keys, dict) else lengths(keys)
            if scalar:
                value = value[0]
        status = 'UNVERIFIED' if not failures else (
            'INVALID' if any(self.diagnostics.get(key, {}).get('status') == 'INVALID' for key in failures) else 'MISSING')
        self.diagnostics[name] = dict(name=name, meaning=name.replace('_', ' '),
            file='geometry.xml', path='notebooklm_geometry_recovery/item', value=value,
            unit='ft', status=status, used=False, dependencies=dependencies,
            reason='Blocked by: ' + ', '.join(failures) if failures else 'Derived from cited recovery items; not used by live physics.')
        return value

    @property
    def wing_area_m2(self):
        """Convert square feet to square metres for SI calculations."""
        if self.wing_area_ft2 is None:
            return None
        return self.wing_area_ft2 * 0.09290304



class Environment:
    """Constant atmosphere and geographic wind for one scenario."""

    def __init__(
        self,
        windspeed=5.0,
        winddirection=180.0,
        air_density=1.225,
        temperature=15.0,
        altitude=None,
        *,
        ground_elevation_msl_m=None,
        input_statuses=None,
    ):
        if rotor_input_number(windspeed) is None or windspeed < 0:
            raise ValueError('Wind speed must be finite and nonnegative')
        if rotor_input_number(winddirection) is None:
            raise ValueError('Wind-from bearing must be finite')
        if rotor_input_number(air_density, positive=True) is None:
            raise ValueError('Air density must be finite and positive')
        if speed_of_sound_mps(temperature) is None:
            raise ValueError('Air temperature must be above absolute zero with a finite speed of sound')
        if ground_elevation_msl_m is None:
            ground_elevation_msl_m = 0.0 if altitude is None else altitude
        elif altitude is not None and ground_elevation_msl_m != altitude:
            raise ValueError('Supply one ground elevation MSL')
        if rotor_input_number(ground_elevation_msl_m) is None:
            raise ValueError('Ground elevation MSL must be finite')
        self.windspeed = windspeed
        self.winddirection = winddirection
        self.air_density = air_density
        self.temperature = temperature
        self.altitude = ground_elevation_msl_m  # Historical name used by the staged API.
        self.input_statuses = {} if input_statuses is None else dict(input_statuses)

    @property
    def ground_elevation_msl_m(self):
        return self.altitude

    def altitude_msl_m(self, height_agl_m):
        """Add runway elevation to clearance, leaving density independent of altitude."""
        altitude = self.ground_elevation_msl_m + height_agl_m
        if not math.isfinite(altitude):
            raise ValueError('Aircraft altitude MSL must be finite')
        return altitude


FLOW_EPS_MPS = 1e-6


@dataclass(frozen=True)
class AircraftState:
    ground_velocity_ned: tuple = (0.0, 0.0, 0.0)
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    height_agl_m: float = 0.0


def world_to_body_matrix(state):
    """Transpose of body-to-NED yaw/pitch/roll rotation (forward/right/down)."""
    cr, sr = math.cos(state.roll), math.sin(state.roll)
    cp, sp = math.cos(state.pitch), math.sin(state.pitch)
    cy, sy = math.cos(state.yaw), math.sin(state.yaw)
    return (
        (cp * cy, cp * sy, -sp),
        (sr * sp * cy - cr * sy, sr * sp * sy + cr * cy, sr * cp),
        (cr * sp * cy + sr * sy, cr * sp * sy - sr * cy, cr * cp),
    )


def transform(matrix, vector):
    return tuple(sum(a * b for a, b in zip(row, vector)) for row in matrix)


def wind_velocity_ned(speed, from_degrees):
    bearing = from_degrees % 360
    cardinal = {0: (1.0, 0.0), 90: (0.0, 1.0), 180: (-1.0, 0.0), 270: (0.0, -1.0)}
    if bearing in cardinal:
        cosine, sine = cardinal[bearing]
    else:
        direction = math.radians(bearing)
        cosine, sine = math.cos(direction), math.sin(direction)
    return (-speed * cosine, -speed * sine, 0.0)


def calculate_aoa(state, environment, incidence_deg):
    values = (*state.ground_velocity_ned, state.roll, state.pitch, state.yaw,
              environment.windspeed, environment.winddirection)
    if not all(math.isfinite(v) for v in values) or environment.windspeed < 0:
        raise ValueError("State and wind must be finite, with non-negative wind speed.")
    wind = wind_velocity_ned(environment.windspeed, environment.winddirection)
    # Air-relative velocity = ground velocity minus wind, in NED axes.
    air_world = tuple(g - w for g, w in zip(state.ground_velocity_ned, wind))
    rotation = world_to_body_matrix(state)
    body = transform(rotation, air_world)
    body_alpha = (math.atan2(body[2], body[0])
                  if math.hypot(body[0], body[2]) >= FLOW_EPS_MPS else None)
    result = dict(wind=wind, air_world=air_world, rotation=rotation,
                  body=body, body_alpha=body_alpha, speed=math.hypot(*air_world),
                  wing=None, alpha=None, wing_rotation=None)
    if incidence_deg is None:
        result['status'] = 'unavailable: wing incidence missing'
        return result
    if not math.isfinite(incidence_deg):
        raise ValueError("Wing incidence must be finite.")
    # Apply mounting incidence once, then alpha = atan2(wing down, forward).
    i = math.radians(incidence_deg)
    wing_rotation = ((math.cos(i), 0.0, -math.sin(i)),
                     (0.0, 1.0, 0.0),
                     (math.sin(i), 0.0, math.cos(i)))
    wing = transform(wing_rotation, body)
    result.update(wing=wing, wing_rotation=wing_rotation)
    if math.hypot(wing[0], wing[2]) < FLOW_EPS_MPS:
        result['status'] = 'undefined: insufficient chord-plane airflow'
    else:
        result.update(alpha=math.atan2(wing[2], wing[0]), status='available')
    return result


def wing_aerodynamics(flow):
    if flow['speed'] == 0.0:
        return dict(status='zero freestream force; rotor wash excluded',
                    force_body_n=(0.0, 0.0, 0.0))
    regime = ''
    if flow['wing'] is not None and flow['wing'][0] <= FLOW_EPS_MPS:
        regime = '; unsupported reverse/near-normal/spanwise flow'
    return dict(status=('unavailable: CL/CD/Cm coefficient model missing; '
                        + ('wing AoA ' + flow['status']) + regime), force_body_n=None)


def format_number(value, places=2):
    """Round only the display string; remove a minus sign on displayed zero."""
    displayed = f"{value:.{places}f}"
    return displayed[1:] if displayed.startswith('-') and float(displayed) == 0 else displayed


def format_quantity(value, unit, places=2, reason="data missing"):
    if value is None:
        return f"Unavailable — {reason}"
    return f"{format_number(value, places)}{unit if unit == '°' else ' ' + unit}"


def format_vector(vector, unit="m/s", places=2, reason="wing incidence missing"):
    if vector is None:
        return f"Unavailable — {reason}"
    return f"({', '.join(format_number(v, places) for v in vector)}) {unit}"


def angle_text(angle, reason="insufficient chord-plane airflow"):
    return format_quantity(None if angle is None else math.degrees(angle),
                           "°", 1, reason)


def flow_condition(flow):
    if flow['speed'] == 0.0:
        return "No freestream airflow"
    if flow['wing'] is None:
        return "Unavailable — wing incidence missing"
    u, v, _ = flow['wing']
    if flow['alpha'] is None:
        return "Spanwise flow" if abs(v) >= FLOW_EPS_MPS else "Insufficient chord-plane airflow"
    if u < -FLOW_EPS_MPS:
        return "Reverse flow"
    if u <= FLOW_EPS_MPS:
        return "Near-normal flow"
    return "Forward flow"


def report_results(flow, aero):
    print("\n--- Results ---")
    print(f"{'Airspeed:':<19}{format_quantity(flow['speed'], 'm/s')}")
    reason = "wing incidence missing" if flow['wing'] is None else "insufficient chord-plane airflow"
    print(f"{'Wing AoA:':<19}{angle_text(flow['alpha'], reason)}")
    lift = "0.00 N" if aero['force_body_n'] == (0.0, 0.0, 0.0) else "Unavailable — aerodynamic model missing"
    print(f"{'Wing lift:':<19}{lift}")
    print(f"{'Flow condition:':<19}{flow_condition(flow)}")


def report_matrix(label, matrix):
    print(f"{label} (dimensionless):")
    if matrix is None:
        print("  Unavailable — wing incidence missing")
    else:
        for row in matrix:
            print("  [" + "  ".join(f"{format_number(v, 6):>9}" for v in row) + "]")


def report_aoa(state, aircraft, flow):
    """Verbose trace only; display rounding never feeds back into calculations."""
    print("\n--- Freestream AoA calculation trace ---")
    print("Prescribed ground velocity NED:", format_vector(state.ground_velocity_ned))
    print("Wind: meteorological FROM, clockwise from north; vertical wind = 0.00 m/s")
    print("Wind velocity NED:", format_vector(flow['wind']))
    print("V_air_NED = V_ground_NED - V_wind_NED:")
    print(f"  {format_vector(state.ground_velocity_ned)} - {format_vector(flow['wind'])}")
    print("  =", format_vector(flow['air_world']))
    print("Incoming airflow = -V_air; airspeed:", format_quantity(flow['speed'], 'm/s'))
    angles = tuple(math.degrees(v) for v in (state.roll, state.pitch, state.yaw))
    print("Prescribed roll/pitch/yaw:", format_vector(angles, 'deg', 1))
    report_matrix("R_world_to_body = transpose(R_body_to_NED)", flow['rotation'])
    print("V_air_body = R_world_to_body @ V_air_NED:", format_vector(flow['body']))
    print("Body AoA:", angle_text(flow['body_alpha']))
    print("Wing incidence from XML:", format_quantity(aircraft.wing_incidence_deg, '°', 1,
                                                     'wing incidence missing'))
    report_matrix("R_body_to_wing (reference wing; incidence only)", flow['wing_rotation'])
    print("V_air_wing = R_body_to_wing @ V_air_body:", format_vector(flow['wing']))
    if flow['alpha'] is None:
        reason = "wing incidence missing" if flow['wing'] is None else "insufficient chord-plane airflow"
        print("Wing AoA:", angle_text(None, reason))
    else:
        u, _, w = flow['wing']
        print(f"Wing chordwise u: {format_quantity(u, 'm/s')}")
        print(f"Wing normal w: {format_quantity(w, 'm/s')}")
        if format_number(u) == format_number(w) == '0.00':
            chord_speed = math.hypot(u, w)
            print("For readable atan2 inputs, normalize by chord-plane speed (dimensionless):")
            print(f"  u/|V_xz| = {format_number(u / chord_speed, 6)}, w/|V_xz| = {format_number(w / chord_speed, 6)}")
            print(f"Wing AoA = atan2(w/|V_xz|, u/|V_xz|) = atan2({format_number(w / chord_speed, 6)}, {format_number(u / chord_speed, 6)}) = {angle_text(flow['alpha'])}")
        else:
            print(f"Wing AoA = atan2(w, u) = atan2({format_number(w)}, {format_number(u)}) = {angle_text(flow['alpha'])}")
    print(f"AoA unavailable when chord-plane speed < {FLOW_EPS_MPS:.1e} m/s.")
    print("Trace values are rounded for display; calculations use full precision.")


def report_details(environment, aircraft, aero):
    print("\n--- Environment and aircraft data ---")
    for label, value in (
        ("Air density", format_quantity(environment.air_density, 'kg/m³')),
        ("Wind speed", format_quantity(environment.windspeed, 'm/s')),
        ("Wind FROM direction", format_quantity(environment.winddirection, '°', 1)),
        ("Temperature", format_quantity(environment.temperature, '°C', 1)),
        ("Ground elevation (MSL)", format_quantity(environment.altitude, 'm')),
        ("Design gross", format_quantity(aircraft.design_gross, 'lb')),
        ("Wing span", format_quantity(aircraft.wing_span_ft, 'ft')),
        ("Wing area", format_quantity(aircraft.wing_area_ft2, 'ft²')),
        ("Wing area (SI)", format_quantity(aircraft.wing_area_m2, 'm²')),
        ("Rotor diameter", format_quantity(aircraft.rotor_diameter_ft, 'ft')),
        ("Rotor blades/hub", format_quantity(aircraft.rotor_blades_per_hub, 'blades', 0)),
        ("Wing freestream force (body)", format_vector(aero['force_body_n'], 'N',
                                                     reason='aerodynamic model missing')),
    ):
        print(f"{label}: {value}")


def ask_float(prompt, default=None, minimum=None, places=2, *, with_status=False):
    while True:
        suffix = f" [{format_number(default, places)}]" if default is not None else " [Enter to leave unknown]"
        answer = input(f"{prompt}{suffix}: ").strip()

        if not answer:
            if with_status:
                return default, 'DEFAULTED' if default is not None else 'UNAVAILABLE'
            return default

        try:
            value = float(answer)
        except ValueError:
            print("Please enter a valid number.")
            continue

        if not math.isfinite(value):
            print("Please enter a finite number.")
            continue

        if minimum is not None and value < minimum:
            print(f"Please enter a value of at least {minimum}.")
            continue

        return (value, 'USER-PRESCRIBED') if with_status else value


def calculate_lift(air_density, airspeed, wing_area_m2, lift_coefficient):
    if None in (air_density, airspeed, wing_area_m2, lift_coefficient):
        return None

    if air_density < 0 or airspeed < 0 or wing_area_m2 <= 0:
        raise ValueError("Density and airspeed must be non-negative; wing area must be positive.")

    # Wing lift L = 1/2 rho V² S CL; no supported CL model is supplied here.
    return 0.5 * air_density * airspeed**2 * wing_area_m2 * lift_coefficient



# Nacelle convention independently checked in NASA TM-81244, printed p. 4 / PDF p. 6.
NACELLE_SOURCE = 'https://ntrs.nasa.gov/api/citations/19810001546/downloads/19810001546.pdf'
LB_TO_KG = 0.45359237


def calculated(value, reason):
    if value is None:
        return unavailable('Explicit force provider returned unavailable data; ' + reason)
    if not math.isfinite(value):
        raise ValueError('Calculated values must be finite')
    return dict(value=value, status='CALCULATED', reason=reason)


def unavailable(reason, status='UNAVAILABLE'):
    return dict(value=None, status=status, reason=reason)


def require_finite(name, value, minimum=None):
    if not math.isfinite(value) or (minimum is not None and value < minimum):
        raise ValueError(f'{name} must be finite' + (f' and at least {minimum}' if minimum is not None else ''))


def takeoff_mass_kg(gross_weight_lb):
    """Aviation gross weight in lb corresponds to lbm at standard gravity.

    Equivalently W_N = W_lbf * 4.4482216152605 and m = W_N / G.
    This selects the XML design-gross configuration, not measured loading.
    """
    if gross_weight_lb is None:
        return None
    require_finite('Gross weight', gross_weight_lb, 0)
    if gross_weight_lb == 0:
        raise ValueError('Takeoff mass must be positive')
    return gross_weight_lb * LB_TO_KG


def rotor_force_body_n(thrust_n, nacelle_angle_deg):
    """Rotor-axis thrust: nacelle 0° forward, 90° up; body z is down."""
    if thrust_n is None or nacelle_angle_deg is None:
        return None
    require_finite('Thrust', thrust_n, 0)
    require_finite('Nacelle angle', nacelle_angle_deg)
    angle = math.radians(nacelle_angle_deg)
    return (thrust_n * math.cos(angle), 0.0, -thrust_n * math.sin(angle))



@dataclass(frozen=True)
class LinearCollectiveModel:
    """Configuration-backed local CT law. evaluate(theta) is the replacement interface.

    A future measured curve/BEMT adapter can implement evaluate(theta) and return
    the same value/status/reason plus validation metadata without changing forces.
    """
    parameters: dict

    @classmethod
    def load(cls, path=None):
        path = Path(path) if path is not None else DATA_DIR / 'collective_model.json'
        try:
            parameters = json.loads(path.read_text())
            if not isinstance(parameters, dict):
                raise ValueError('Configuration must be an object')
            return cls(dict(parameters, configuration_source=str(path)))
        except (OSError, ValueError) as error:
            return cls({'load_error': str(error), 'configuration_source': str(path)})

    def evaluate(self, theta, *, allow_illustrative=False):
        p = self.parameters
        metadata = dict(model='linear-collective',
                        calibration_status='UNCALIBRATED',
                        experimental_validation_status='NOT VALIDATED',
                        configuration_source=p.get('configuration_source'),
                        source=p.get('source'), condition=p.get('reference_condition'),
                        theta_deg=theta)

        def fail(reason):
            return dict(unavailable(reason), **metadata)

        def finite(value):
            return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)

        if not finite(theta):
            return fail('Pilot collective must be a finite number in degrees')
        if p.get('load_error'):
            return fail('UNCALIBRATED: configuration unavailable: ' + p['load_error'])
        bounds = p.get('pitch_bounds', {})
        if not isinstance(bounds, dict):
            return fail('Invalid pitch bounds configuration')
        lo, hi = bounds.get('minimum_deg'), bounds.get('maximum_deg')
        basis = bounds.get('basis')
        if (not finite(lo) or not finite(hi) or lo >= hi or
                basis not in ('documented', 'provisional-software') or not bounds.get('source')):
            return fail('Finite, sourced pitch bounds and documented/provisional-software basis required')
        metadata.update(pitch_bounds=dict(bounds))
        if not lo <= theta <= hi:
            return fail(f'Collective outside {basis} bounds [{lo}, {hi}] deg')
        names = ('CT_reference', 'k_theta_per_deg', 'theta_reference_deg')
        missing = [name for name in (*names, 'reference_condition') if p.get(name) is None]
        if missing:
            return fail('UNCALIBRATED: missing ' + ', '.join(missing))
        if any(not finite(p[name]) for name in names):
            return fail('UNCALIBRATED: model parameters must be finite numbers')
        if p['CT_reference'] < 0 or not lo <= p['theta_reference_deg'] <= hi:
            return fail('Invalid reference CT or reference pitch outside model bounds')
        if not p.get('source') or not p.get('reference_condition'):
            return fail('UNCALIBRATED: parameter source and reference condition required')
        kind = p.get('parameter_status')
        if kind == 'illustrative':
            if not allow_illustrative:
                return fail('Illustrative parameters require explicit mathematical-test opt-in')
            metadata.update(calibration_status='ILLUSTRATIVE — MATHEMATICAL TEST ONLY')
        elif kind == 'calibrated':
            metadata.update(calibration_status='CALIBRATED — EXPERIMENTAL VALIDATION SEPARATE')
        else:
            return fail('UNCALIBRATED: parameter_status must establish calibrated or illustrative data')
        ct = p['CT_reference'] + p['k_theta_per_deg'] * (theta - p['theta_reference_deg'])
        if not math.isfinite(ct) or ct < 0:
            return fail('Linear approximation produced negative/nonfinite CT; no extrapolated thrust available')
        return dict(calculated(ct, 'CT = CT_reference + k_theta * (theta - theta_reference)'),
                    ct_parameters={name: p[name] for name in names}, **metadata)


def calculate_collective_proprotor(side, aircraft, environment, theta, model=None, *, allow_illustrative=False):
    """Evaluate each side separately, then connect supported CT to the existing SI thrust law."""
    if side not in ('left', 'right'):
        raise ValueError('Proprotor side must be left or right')
    coefficient = (model if model is not None else LinearCollectiveModel.load()).evaluate(
        theta, allow_illustrative=allow_illustrative)
    calibration = coefficient.get('calibration_status') or ''
    kind = 'ILLUSTRATIVE LINEAR MODEL' if 'ILLUSTRATIVE' in calibration else 'CONFIGURED LINEAR MODEL'
    metadata = dict(coefficient, side=side, thrust_coefficient=coefficient['value'],
                    ct_status=coefficient['status'], ct_data_kind=kind, ct_reason=coefficient['reason'])
    if coefficient['value'] is None:
        return metadata
    thrust = calculate_fixed_ct_proprotor(side, aircraft, environment, ct_override=coefficient['value'])
    # Preserve force-law availability and SI inputs, replace fixed-CT provenance.
    for key in ('value', 'status', 'reason'):
        metadata.pop(key)
    if thrust['status'] == 'CALCULATED':
        thrust['reason'] = coefficient['reason'] + '; T = CT rho A (Omega R)^2'
    thrust.update(metadata, label='LOCAL COLLECTIVE APPROXIMATION — ' + coefficient['calibration_status'],
                  source_status=coefficient['calibration_status'],
                  assumptions=('Local pitch response only; fixed RPM. No inflow, stall, power limits, '
                               'ground effect, interference, wind response or realistic climb prediction.'))
    return thrust


def calculate_proprotor(side, aircraft, environment, *, rotor_model='unsupported', ct_override=None,
                       collective_deg=None, ct_model=None, allow_illustrative=False):
    """Evaluate one real-rotor model's readiness; never infer thrust from rating.

    RPM, diameter and engine rating do not establish collective, mast power or
    CT/CQ. The opt-in fixed-CT path is an illustrative force assumption.
    A hover momentum estimate also needs explicit induced-power input
    and cannot be reused as a climb/ground-effect thrust law.
    """
    if side not in ('left', 'right'):
        raise ValueError('Proprotor side must be left or right')
    if rotor_model in ('linear-collective', 'prototype-collective'):
        if ct_override is not None:
            raise ValueError('CT override requires prototype-fixed-ct mode')
        return calculate_collective_proprotor(side, aircraft, environment, collective_deg, ct_model,
                                             allow_illustrative=allow_illustrative)
    if collective_deg is not None or ct_model is not None or allow_illustrative:
        raise ValueError('Collective inputs require linear-collective mode')
    if rotor_model == 'prototype-fixed-ct':
        return calculate_fixed_ct_proprotor(side, aircraft, environment, ct_override=ct_override)
    if rotor_model != 'unsupported':
        raise ValueError(f'Unknown rotor model: {rotor_model}')
    if ct_override is not None:
        raise ValueError('CT override requires prototype-fixed-ct mode')
    missing = []
    for label, value in (('rotor diameter', aircraft.rotor_diameter_ft),
                         ('hover RPM', aircraft.hover_rotor_rpm),
                         ('engine takeoff rating', aircraft.engine_takeoff_shp)):
        if value is None:
            missing.append(label)
        elif not math.isfinite(value) or value <= 0:
            return unavailable(f'{side}: invalid {label}')
    if not math.isfinite(environment.air_density) or environment.air_density <= 0:
        return unavailable(f'{side}: positive finite air density required')
    missing.extend((f'{side} commanded/available rotor mast power',
                    f'{side} collective and supported thrust/torque performance map'))
    result = unavailable('; '.join(missing))
    result.update(side=side, rotor_shaft_power_w=None,
                  model='XV-15 thrust model unavailable; ideal hover estimate not substituted',
                  source='rotor.xml: proprotor_and_drive_system; engine.xml: engine_data; relationships.xml: transmission_efficiency')
    return result


PROTOTYPE_LABEL = 'PROTOTYPE ESTIMATE — FIXED CT, FIXED RPM'
PROTOTYPE_EXCLUSIONS = ('Wing download, ground effect, rotor interference and other aerodynamic loads '
                        'are excluded from this force balance, not established as physically zero. '
                        'Entered wind is excluded from rotor thrust and motion; no windy-hover claim. '
                        'Fixed CT/RPM do not respond to collective, inflow, climb speed or active control. '
                        'No realistic climb performance or engine power demand is predicted.')


COLLECTIVE_EXCLUSIONS = ('Wing download, ground effect, rotor interference and other aerodynamic loads '
                         'are EXCLUDED, not measured zero. Wind, inflow response, stall and power limits '
                         'are excluded. Fixed RPM; constant selected pitch per rotor. '
                         'Software mechanics exercise; NOT XV-15 aircraft predictions.')


def calculate_fixed_ct_proprotor(side, aircraft, environment, *, ct_override=None, rpm_override=None):
    """One independent rotor evaluation in the rotorcraft CT convention.

    D_m = D_ft * 0.3048; R = D_m/2; A = pi R²; Omega = RPM*2*pi/60.
    T = CT rho A (Omega R)², with the unprimed shaft speed per CR-177436
    List of Symbols pp. xiv–xv. No engine/shaft/induced power is inferred.
    """
    if side not in ('left', 'right'):
        raise ValueError('Proprotor side must be left or right')
    ct = aircraft.prototype_thrust_coefficient if ct_override is None else ct_override
    inputs = dict(rotor_diameter_ft=aircraft.rotor_diameter_ft,
                  hover_rotor_rpm=aircraft.hover_rotor_rpm if rpm_override is None else rpm_override,
                  air_density=environment.air_density, thrust_coefficient=ct)
    metadata = dict(side=side, model='prototype-fixed-ct', label=PROTOTYPE_LABEL,
                    source_status='ILLUSTRATIVE / SOFTWARE-TEST ONLY — not measured or verified XV-15 data',
                    source=('explicit CT override assumption' if ct_override is not None else
                            'rotor.xml: proprotor_and_drive_system/prototype_thrust_model/thrust_coefficient'),
                    thrust_coefficient=ct, ct_status='ASSUMED' if ct is not None else 'UNAVAILABLE',
                    ct_data_kind='RUNTIME ASSUMPTION' if ct_override is not None else 'XML PROTOTYPE ASSUMPTION',
                    assumptions=PROTOTYPE_EXCLUSIONS, inputs=inputs,
                    engine_power_w=None, rotor_shaft_power_w=None, induced_power_w=None)
    errors = []
    for name, value in inputs.items():
        if value is None:
            errors.append(f'missing {name}')
        elif not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0 or (
                name in ('rotor_diameter_ft', 'air_density') and value == 0):
            errors.append(f'invalid {name}: {value!r}')
    if errors:
        return dict(unavailable(f"{side}: " + '; '.join(errors)), **metadata)
    try:
        diameter = inputs['rotor_diameter_ft'] * .3048
        radius = diameter / 2
        area = math.pi * radius**2
        omega = inputs['hover_rotor_rpm'] * (2 * math.pi / 60)
        thrust = ct * inputs['air_density'] * area * (omega * radius)**2
        result = calculated(thrust, 'T = CT rho A (Omega R)^2; ' + PROTOTYPE_LABEL)
    except (OverflowError, ValueError):
        return dict(unavailable(f'{side}: nonfinite derived thrust from supplied inputs'), **metadata)
    result.update(metadata, diameter_m=diameter, radius_m=radius, disk_area_m2=area,
                  angular_speed_rad_s=omega)
    return result


# Mechanical horsepower: 550 ft lbf/s, expressed in SI.
SHP_TO_W = 745.6998715822702


def ideal_hover_from_induced_power(diameter_m, density_kg_m3, induced_power_w):
    """Isolated uniform actuator disk in static OGE hover; never a climb law.

    T = 2 rho A vi² and Pi = T vi imply T = (Pi sqrt(2 rho A))**(2/3).
    Pi is ideal induced power, NOT engine or total rotor shaft power.
    """
    for name, value in (('Diameter', diameter_m), ('Density', density_kg_m3)):
        require_finite(name, value, 0)
        if value == 0:
            raise ValueError(name + ' must be positive')
    require_finite('Induced power', induced_power_w, 0)
    area = math.pi * (diameter_m / 2)**2
    thrust = (induced_power_w * math.sqrt(2 * density_kg_m3 * area))**(2 / 3)
    result = calculated(thrust, 'Ideal static isolated OGE disk; T = (Pi sqrt(2 rho A))^(2/3)')
    result.update(model='IDEAL HOVER ONLY — not an XV-15 prediction', thrust_n=thrust,
                  disk_area_m2=area, induced_power_w=induced_power_w,
                  induced_velocity_mps=math.sqrt(thrust / (2 * density_kg_m3 * area)))
    return result


def estimate_proprotor_hover(side, aircraft, environment, *, engine_power_w,
                             transmission_efficiency, ideal_power_fraction):
    """Explicit per-side power allocation; no implicit cross-shaft split.

    ideal_power_fraction = ideal induced power / rotor shaft power (a hover
    figure-of-merit style closure). No measured value is supplied by the XML.
    Setting it to 1 explicitly selects a lossless rotor idealization.
    """
    if side not in ('left', 'right'):
        raise ValueError('Proprotor side must be left or right')
    inputs = (engine_power_w, transmission_efficiency, ideal_power_fraction,
              aircraft.rotor_diameter_ft, environment.air_density)
    if any(value is None for value in inputs):
        result = unavailable('Explicit engine power, transmission efficiency, ideal power fraction, diameter and density required')
        result.update(side=side, engine_power_w=engine_power_w, rotor_shaft_power_w=None,
                      induced_power_w=None, thrust_n=None)
        return result
    require_finite('Engine power', engine_power_w, 0)
    for name, value in (('Transmission efficiency', transmission_efficiency),
                        ('Ideal power fraction', ideal_power_fraction)):
        require_finite(name, value, 0)
        if not 0 < value <= 1:
            raise ValueError(name + ' must be in (0, 1]')
    shaft = engine_power_w * transmission_efficiency
    result = ideal_hover_from_induced_power(aircraft.rotor_diameter_ft * .3048,
                                           environment.air_density, shaft * ideal_power_fraction)
    result.update(side=side, engine_power_w=engine_power_w, rotor_shaft_power_w=shaft,
                  transmission_efficiency=transmission_efficiency,
                  ideal_power_fraction=ideal_power_fraction,
                  assumptions='Explicit per-side engine allocation; steady still-air OGE hover; uniform incompressible disk; no swirl, profile loss model, ground effect, interference or wing download')
    return result


def report_rated_ideal_hover(aircraft, environment):
    """Conditional rating-based ceiling, separated from live motion and wind."""
    print('\nIDEAL RATED-POWER HOVER SCENARIO — NOT XV-15 PREDICTIONS')
    print('Assume each engine supplies its XML takeoff rating to its corresponding rotor; no crossfeed or accessory deduction.')
    print('Apply reported XML transmission efficiency conditionally; assume all mast power becomes ideal induced power (fraction = 1).')
    print('Still-air static OGE disks; entered wind and ground contact are excluded. No takeoff trajectory is inferred.')
    for side in ('left', 'right'):
        rating = aircraft.engine_takeoff_shp
        row = estimate_proprotor_hover(side, aircraft, environment,
            engine_power_w=None if rating is None else rating * SHP_TO_W,
            transmission_efficiency=aircraft.transmission_efficiency, ideal_power_fraction=1.0)
        print(f"  {side}: {row['status']} | {row['reason']}")
        for key, unit in (('engine_power_w', 'W'), ('rotor_shaft_power_w', 'W'),
                          ('induced_power_w', 'W'), ('thrust_n', 'N')):
            print(f"    {key}: {format_quantity(row[key], unit)}")
    print('Equations')
    print('  Shaft power = η × engine power')
    print('  Pᵢ = induced power fraction × shaft power')
    print('  A = π(D/2)²')
    print('  T = (Pᵢ√(2ρA))²⁄³')


def vertical_force_balance(mass_kg, left_thrust_n, right_thrust_n,
                           left_angle_deg=90.0, right_angle_deg=90.0,
                           other_vertical_force_n=None):
    """Up positive. Other loads must be supplied explicitly, including exclusions."""
    if mass_kg is None:
        return unavailable('Selected takeoff mass missing: mass.xml design_gross')
    require_finite('Mass', mass_kg, 0)
    if mass_kg == 0:
        raise ValueError('Mass must be positive')
    weight = mass_kg * G
    left = rotor_force_body_n(left_thrust_n, left_angle_deg)
    right = rotor_force_body_n(right_thrust_n, right_angle_deg)
    rotor_up = None if left is None or right is None else -left[2] - right[2]
    if left is None or right is None or other_vertical_force_n is None:
        result = unavailable('Both rotor thrusts, nacelle angles and explicit other vertical loads are required')
        result.update(aircraft_weight_n=weight, total_rotor_vertical_force_n=rotor_up,
                      net_vertical_force_n=None, vertical_acceleration_mps2=None)
        return result
    require_finite('Other vertical force', other_vertical_force_n)
    net = rotor_up + other_vertical_force_n - weight
    result = calculated(net, 'F_up = T_L sin(beta_L) + T_R sin(beta_R) + F_other - m g; a = F_up / m')
    result.update(aircraft_weight_n=weight, total_rotor_vertical_force_n=rotor_up,
                  net_vertical_force_n=net, vertical_acceleration_mps2=net / mass_kg)
    return result


def integrate_vertical(height_agl_m, vertical_velocity_mps, mass_kg, net_vertical_force_n, timestep_s):
    """Exact constant-force step; forces must be reevaluated each timestep.

    Unilateral ground constraint: support cancels negative force while at rest.
    Any ground crossing is arrested at ground level with zero downward velocity.
    This contact constraint is not a landing or impact-response model.
    """
    for name, value in (('Height', height_agl_m), ('Velocity', vertical_velocity_mps),
                        ('Timestep', timestep_s)):
        require_finite(name, value)
    if height_agl_m < 0 or timestep_s <= 0:
        raise ValueError('Height must be nonnegative and timestep positive')
    if mass_kg is None or net_vertical_force_n is None:
        result = unavailable('Motion not advanced: mass or net vertical force unavailable')
        result.update(height_agl_m=height_agl_m, vertical_velocity_mps=vertical_velocity_mps,
                      vertical_acceleration_mps2=None, ground_support_n=None, takeoff_status='UNAVAILABLE', advanced=False)
        return result
    require_finite('Mass', mass_kg, 0)
    require_finite('Net force', net_vertical_force_n)
    if mass_kg == 0:
        raise ValueError('Mass must be positive')
    grounded = height_agl_m == 0 and vertical_velocity_mps <= 0
    support = max(0.0, -net_vertical_force_n) if grounded else 0.0
    acceleration = (net_vertical_force_n + support) / mass_kg
    velocity = max(0.0, vertical_velocity_mps) if grounded else vertical_velocity_mps
    height = height_agl_m + velocity * timestep_s + .5 * acceleration * timestep_s**2
    velocity += acceleration * timestep_s
    if height <= 0:
        height, velocity = 0.0, 0.0
    result = calculated(height, 'h_new = h + v dt + 0.5 a dt²; v_new = v + a dt; unilateral ground support')
    result.update(height_agl_m=height, vertical_velocity_mps=velocity,
                  vertical_acceleration_mps2=acceleration, ground_support_n=support,
                  takeoff_status='AIRBORNE' if height > 0 else 'GROUNDED', advanced=True)
    return result


def simulate_takeoff(aircraft, environment, duration_s=5.0, timestep_s=.1, force_provider=None,
                     *, rotor_model='unsupported', ct_override=None, collective_deg=None,
                     ct_model=None, allow_illustrative=False, capture_animation=False):
    """Run vertical-only motion; a supplied provider must establish forces each step.

    Provider(time, height, upward_velocity) returns left/right thrust and explicit
    other_vertical_force_n in SI. It is an extension point, not aircraft data.
    Default XV-15 execution stops at the first unsupported force evaluation.
    Prototype mode holds XML RPM and selected CT fixed, excluding other loads
    and wind explicitly; density is the scenario input throughout the run.
    """
    require_finite('Duration', duration_s, 0)
    require_finite('Timestep', timestep_s, 0)
    if timestep_s == 0:
        raise ValueError('Timestep must be positive')
    if rotor_model not in ('unsupported', 'prototype-fixed-ct', 'prototype-collective'):
        raise ValueError(f'Unknown rotor model: {rotor_model}')
    if ct_override is not None and rotor_model != 'prototype-fixed-ct':
        raise ValueError('CT override requires prototype-fixed-ct mode')
    prototype = rotor_model in ('prototype-fixed-ct', 'prototype-collective')
    if force_provider is not None and prototype:
        raise ValueError('Choose a prototype rotor model or an external force provider')
    if rotor_model != 'prototype-collective' and (collective_deg is not None or ct_model is not None or allow_illustrative):
        raise ValueError('Collective inputs require prototype-collective mode')
    if rotor_model == 'prototype-collective':
        ct_model = ct_model if ct_model is not None else LinearCollectiveModel.load()
    pitches = collective_deg if isinstance(collective_deg, dict) else dict(left=collective_deg, right=collective_deg)

    def rotor(side):
        options = dict(rotor_model=rotor_model, ct_override=ct_override)
        if rotor_model == 'prototype-collective':
            options.update(collective_deg=pitches.get(side), ct_model=ct_model, allow_illustrative=allow_illustrative)
        return calculate_proprotor(side, aircraft, environment, **options)
    for name in ('rotor_diameter_ft', 'hover_rotor_rpm', 'prototype_thrust_coefficient'):
        aircraft.diagnostics[name]['used'] = (prototype and
            (name != 'prototype_thrust_coefficient' or (rotor_model == 'prototype-fixed-ct' and ct_override is None)))
    mass = takeoff_mass_kg(aircraft.design_gross)
    time, height, velocity = 0.0, 0.0, 0.0
    history = []
    animation_frames = [] if capture_animation else None

    def record_frame():
        angle = aircraft.nacelle_angle_deg
        contact_status = 'GROUNDED' if height == 0 else 'AIRBORNE'
        illustrative = force_provider is not None or any(
            rotor['value'] is not None and (
                rotor.get('ct_status') == 'ASSUMED' or illustrative_rotor_status(
                    rotor.get('source_status') or rotor.get('calibration_status')))
            for rotor in (left, right)
        )
        animation_frames.append(dict(
            phase='Phase 1', simulation_time_s=time, height_agl_m=height,
            forward_distance_m=0.0, lateral_distance_m=0.0, forward_velocity_mps=0.0,
            lateral_velocity_mps=0.0, vertical_velocity_mps=velocity, pitch_attitude_deg=None,
            roll_attitude_deg=None, heading_deg=None, left_nacelle_deg=angle, right_nacelle_deg=angle,
            left=left.copy(), right=right.copy(), balance=balance.copy(), rotor_model=rotor_model,
            external_force_provider=force_provider is not None,
            trajectory_status='ILLUSTRATIVE / SOFTWARE-TEST ONLY' if illustrative else motion['status'],
            contact_status=contact_status,
            motion=dict(motion, height_agl_m=height, vertical_velocity_mps=velocity,
                        value=None if motion['value'] is None else height,
                        takeoff_status=contact_status if motion['status'] == 'CALCULATED' else motion['takeoff_status']),
        ))

    left = rotor('left')
    right = rotor('right')
    while True:
        if force_provider is None:
            left = rotor('left')
            right = rotor('right')
        # Algebraic zero implements explicit exclusions; it is not measured zero load.
        other = 0.0 if prototype else None
        if force_provider is not None:
            forces = force_provider(time, height, velocity)
            left = calculated(forces['left_proprotor_thrust_n'], 'Explicit external force provider; not validated XV-15 data')
            right = calculated(forces['right_proprotor_thrust_n'], 'Explicit external force provider; not validated XV-15 data')
            other = forces['other_vertical_force_n']
        balance = vertical_force_balance(mass, left['value'], right['value'],
                                         aircraft.nacelle_angle_deg, aircraft.nacelle_angle_deg, other)
        if aircraft.nacelle_angle_deg is not None and aircraft.nacelle_angle_deg != 90:
            balance.update(value=None, status='UNSUPPORTED', net_vertical_force_n=None,
                           vertical_acceleration_mps2=None,
                           reason='Vertical-only simulation requires the 90 degree helicopter configuration; horizontal force/attitude dynamics excluded.')
        dt = min(timestep_s, max(0.0, duration_s - time))
        motion = integrate_vertical(height, velocity, mass, balance.get('net_vertical_force_n'), dt or timestep_s)
        if dt == 0 and motion['advanced']:
            motion.update(height_agl_m=height, vertical_velocity_mps=velocity, advanced=False,
                          takeoff_status='AIRBORNE' if height > 0 else 'GROUNDED')
        if balance['status'] == 'UNSUPPORTED':
            motion.update(status='UNSUPPORTED', reason=balance['reason'])
        if animation_frames is not None:
            record_frame()
        if motion['status'] != 'CALCULATED' or dt == 0:
            break
        time += dt
        height, velocity = motion['height_agl_m'], motion['vertical_velocity_mps']
        # Record the force from the step ending at this state for the history plot.
        history.append(dict(time_s=time, net_vertical_force_n=balance.get('net_vertical_force_n'), **motion))
        if time >= duration_s:
            if animation_frames is not None:
                record_frame()
            break
    result = dict(left=left, right=right, balance=balance, motion=motion,
                  left_proprotor_thrust_n=left['value'], right_proprotor_thrust_n=right['value'],
                  takeoff_mass_kg=mass, elapsed_s=time, history=history,
                  other_vertical_force_n=other, nacelle_angle_deg=aircraft.nacelle_angle_deg,
                  rotor_model=rotor_model, external_force_provider=force_provider is not None,
                  excluded_loads=(COLLECTIVE_EXCLUSIONS if rotor_model == 'prototype-collective' else
                                                         PROTOTYPE_EXCLUSIONS if prototype else None))
    if animation_frames is not None:
        result['animation_frames'] = tuple(animation_frames)
    return result


@dataclass(frozen=True)
class TransitionState:
    """Heading-aligned inertial state in SI, with positive altitude and up velocity.

    Lateral displacement is positive right of the fixed heading. Pitch is
    selected for each load evaluation. Attitude is outside the motion integrator.
    """
    height_agl_m: float
    vertical_velocity_mps: float
    elapsed_s: float
    left_proprotor_thrust_n: float | None
    right_proprotor_thrust_n: float | None
    left_nacelle_angle_deg: float | None
    right_nacelle_angle_deg: float | None
    forward_velocity_mps: float = 0.0
    forward_distance_m: float = 0.0
    pitch_attitude_deg: float | None = None
    heading_deg: float = 0.0
    lateral_velocity_mps: float = 0.0
    lateral_distance_m: float = 0.0
    roll_attitude_deg: float | None = None
    body_rates_rad_s: tuple = (0.0, 0.0, 0.0)
    spatial_flow: bool = True
    body_rate_mode: str | None = None
    body_rates_source: str = ''
    illustrative_hub_offsets_m: tuple | None = None


def initialize_transition(takeoff_result):
    """Copy the last retained Phase 1 state, including unsuccessful runs."""
    r = takeoff_result
    return TransitionState(r['motion']['height_agl_m'], r['motion']['vertical_velocity_mps'],
                           r['elapsed_s'], r['left_proprotor_thrust_n'], r['right_proprotor_thrust_n'],
                           r['nacelle_angle_deg'], r['nacelle_angle_deg'])


def validate_transition_angle(angle):
    """Provisional software range only; not XV-15 operational conversion limits."""
    if isinstance(angle, bool) or not isinstance(angle, (int, float)) or not math.isfinite(angle) or not 0 <= angle <= 90:
        raise ValueError('Nacelle angle must be finite within provisional software range [0, 90] degrees')
    return angle


def planar_force_balance(mass_kg, forward_force_n=None, upward_force_n=None):
    """Phase 2B interface: explicit NET forces, including gravity, in level axes.

    Missing forces remain unknown. Each available component is divided by mass.
    """
    if mass_kg is not None:
        require_finite('Mass', mass_kg, 0)
        if mass_kg == 0:
            raise ValueError('Mass must be positive')
    for force in (forward_force_n, upward_force_n):
        if force is not None:
            require_finite('Net force', force)
    return dict(forward_acceleration_mps2=None if mass_kg is None or forward_force_n is None else forward_force_n / mass_kg,
                vertical_acceleration_mps2=None if mass_kg is None or upward_force_n is None else upward_force_n / mass_kg)


@dataclass(frozen=True)
class TransitionPolar:
    """Strictly increasing wing AoA in degrees, with dimensionless CL and CD."""

    rows: tuple
    source: str
    status: str
    user_source: str | None = None

    @classmethod
    def load(cls, path, source=None):
        with Path(path).open(newline='', encoding='utf-8-sig') as stream:
            reader = csv.reader(stream)
            if next(reader, None) != ['alpha_deg', 'cl', 'cd']:
                raise ValueError('Coefficient CSV header must be alpha_deg,cl,cd (dimensionless CL and CD)')
            rows = []
            for line, row in enumerate(reader, 2):
                try:
                    alpha, cl, cd = map(float, row)
                    require_finite('alpha_deg', alpha)
                    require_finite('CL', cl)
                    require_finite('CD', cd, 0)
                    if rows and alpha <= rows[-1][0]:
                        raise ValueError('alpha_deg must be strictly increasing')
                except ValueError as exc:
                    raise ValueError(f'Coefficient CSV line {line}: {exc}') from exc
                rows.append((alpha, cl, cd))
        if len(rows) < 2:
            raise ValueError('Coefficient CSV requires at least two rows')
        return cls(tuple(rows), str(path), 'USER-SUPPLIED / UNVALIDATED', source)

    def coefficients(self, alpha_deg):
        if not self.rows[0][0] <= alpha_deg <= self.rows[-1][0]:
            return None
        for lower, upper in zip(self.rows, self.rows[1:]):
            if alpha_deg <= upper[0]:
                fraction = (alpha_deg - lower[0]) / (upper[0] - lower[0])
                return tuple(a + fraction * (b - a) for a, b in zip(lower[1:], upper[1:]))


SIMPLIFIED_TRANSITION_LABEL = 'SIMPLIFIED ILLUSTRATIVE TRANSITION'
# Editable software-test assumptions. CL and CD are dimensionless.
SIMPLIFIED_TRANSITION_CL = 0.50
SIMPLIFIED_TRANSITION_CD = 0.08


@dataclass(frozen=True)
class XV15RotorFlow:
    """Resolved C_RF and advance ratios, or externally supplied equivalents."""

    source: str
    left_force_coefficient: float | None = None
    right_force_coefficient: float | None = None
    left_advance_ratio: float | None = None
    right_advance_ratio: float | None = None
    assumptions: str = ''


@dataclass(frozen=True)
class XV15InPlaneState:
    """Sourced per-rotor inputs at the evaluated operating point.

    Use local rotor conventions for cyclic controls and wind-mast flapping.
    Angles are radians. Supply a sourced operating value for A-30's C1R/L
    as h_inflow_c1_per_rotor. The legacy coefficient is an illustrative
    candidate that requires explicit opt-in.
    """

    source: str = ''
    assumptions: str = ''
    lift_slope_per_rad: float | None = None
    cs0: float | None = None
    cs1: float | None = None
    cs2: float | None = None
    cc1: float | None = None
    cc2: float | None = None
    h_lambda_coefficient: float | None = None
    profile_drag_factor: float | None = None
    induced_inflow: float | None = None
    inflow_distribution: float | None = None
    inflow_distribution_coefficients: tuple | None = None
    coning_rad: float | None = None
    longitudinal_flap_rad: float | None = None
    lateral_flap_rad: float | None = None
    lateral_cyclic_mast_rad: float | None = None
    longitudinal_cyclic_mast_rad: float | None = None
    # Optional Appendix A raw inputs. Each twist tuple is (TW1n, TW2n, TW3n, TW4n).
    blade_lift_a0: float | None = None
    blade_lift_a1: float | None = None
    blade_lift_a2: float | None = None
    root_collective_rad: float | None = None
    twist_stations: tuple | None = None
    twist_active_segments: int | None = None
    geometric_twist_stations: tuple | None = None
    rotor_center_pitch_rad: float | None = None
    zero_lift_angle_rad: float | None = None
    twist_terms_n0: tuple | None = None
    twist_terms_n1: tuple | None = None
    twist_terms_n2: tuple | None = None
    twist_terms_n3: tuple | None = None
    blade_drag_delta0: float | None = None
    blade_drag_delta1_per_rad: float | None = None
    blade_drag_delta2_per_rad2: float | None = None
    cdmax: float | None = None
    cdalph: float | None = None
    cdlim: float | None = None
    cdmach: float | None = None
    cdfact: float | None = None
    blade_flapping_inertia_kg_m2: float | None = None
    coning_hub_spring_nm_per_rad: float | None = None
    flapping_spring_nm_per_rad: float | None = None
    precone_rad: float | None = None
    tw34_rad: float | None = None
    tip_loss_factor: float | None = None
    ground_effect_factor: float | None = None
    washout: float | None = None
    side_by_side_factor: float | None = None
    tandem_factor: float | None = None
    hub_height_agl_m: float | None = None
    # A-22 wind-mast flapping matrices (row-major), forcing, and prior a-bar1/b-bar1 in SI.
    flapping_c_matrix: tuple | None = None
    flapping_a_matrix: tuple | None = None
    flapping_forcing_nm: tuple | None = None
    flapping_prior_rad: tuple | None = None
    flapping_step_s: float | None = None
    h_inflow_c1_per_rotor: float | None = None
    reference_assumed_fields: tuple = ()
    reference_input_source: str = ''
    report_input_sources: tuple = ()


@dataclass(frozen=True)
class XV15RotorOperatingPoint:
    """Shaft RPM and local loads in newtons per rotor at the operating point.

    The local mast vector is (-H, Y, -T). The positive lateral direction
    follows the side-specific mast basis, mirrored across the aircraft.
    """

    rpm: float | None = None
    t_n: float | None = None
    h_n: float | None = None
    y_n: float | None = None
    rpm_source: str = ''
    rpm_status: str = 'PROVIDED'
    t_source: str = ''
    t_status: str = 'PROVIDED'
    in_plane_force_source: str = ''
    in_plane_force_status: str = 'PROVIDED'
    in_plane_state: XV15InPlaneState | None = None
    reference_assumed: bool = False


@dataclass(frozen=True)
class XV15RotorHubGeometry:
    """Matched CG and right-hand shaft pivot datum coordinates, all in meters.

    Datum tuples are station line (aft), butt line (right) and waterline (up).
    The A-19 left rotor equations mirror the right-hand lever terms.
    """

    cg_datum_m: tuple
    shaft_pivot_datum_m: tuple
    mast_length_m: float

    def lever_terms_m(self, beta_rad, phi_rad):
        cg = tuple(map(rotor_input_number, self.cg_datum_m))
        pivot = tuple(map(rotor_input_number, self.shaft_pivot_datum_m))
        mast_length = rotor_input_number(self.mast_length_m, positive=True)
        if mast_length is None or None in (*cg, *pivot):
            return (None, None, None)
        sl_cg, bl_cg, wl_cg = cg
        sl_sp, bl_sp, wl_sp = pivot
        mast_in_pitch_plane = mast_length * math.cos(phi_rad)
        return (
            sl_cg - sl_sp + mast_in_pitch_plane * math.sin(beta_rad),
            bl_sp - bl_cg + mast_length * math.sin(phi_rad),
            wl_sp - wl_cg + mast_in_pitch_plane * math.cos(beta_rad),
        )


@dataclass(frozen=True)
class XV15RotorInputs:
    """Per-step inputs in the CR-166536 conventions.

    Body U, V, W point forward, right and down. Rates are p, q, r in rad/s.
    Hub offsets are the report's common LXH, LYH, LZH lever terms in meters
    for symmetric hub geometry, with its left/right signs applied below.
    """

    source: str
    body_velocity_mps: tuple = (None, None, None)
    body_rates_rad_s: tuple = (None, None, None)
    hub_offsets_m: tuple = (None, None, None)
    lateral_mast_tilt_deg: float | None = None
    left: XV15RotorOperatingPoint = XV15RotorOperatingPoint()
    right: XV15RotorOperatingPoint = XV15RotorOperatingPoint()
    assumptions: str = ''
    hub_geometry: XV15RotorHubGeometry | None = None
    lateral_mast_tilt_source: str = ''
    planar_kinematics: bool = False
    left_hub_offset_body_m: tuple | None = None
    right_hub_offset_body_m: tuple | None = None
    left_hub_offset_source: str = ''
    right_hub_offset_source: str = ''
    body_rate_mode: str | None = None
    body_rates_source: str = ''
    illustrative_hub_offsets: bool = False
    report_geometry_unresolved: str = ''


ILLUSTRATIVE_ROTOR_FLOW = 'ILLUSTRATIVE / UNVALIDATED'
ILLUSTRATIVE_CALCULATION = 'CALCULATED / ' + ILLUSTRATIVE_ROTOR_FLOW
ILLUSTRATIVE_HY_SOURCE = 'TMPE software-test assumption'
# Per-rotor defaults in the units of IN_PLANE_STATE_FIELDS. Only used for unavailable inputs.
ILLUSTRATIVE_HY_DEFAULTS = dict(
    lift_slope_per_rad=5.0, cs0=0.4, cs1=0.25, cs2=0.2, cc1=0.15, cc2=0.10,
    profile_drag_factor=0.02, induced_inflow=0.08, inflow_distribution=1.0,
    coning_rad=0.03, longitudinal_flap_rad=0.02, lateral_flap_rad=0.01,
    lateral_cyclic_mast_rad=0.0, longitudinal_cyclic_mast_rad=0.0, h_inflow_c1_per_rotor=0.15,
)
ASSUMED_REFERENCE_INPUT = 'ASSUMED / REFERENCE CONDITION'
ASSUMED_REFERENCE_CALCULATION = 'CALCULATED / ASSUMED REFERENCE INPUTS / UNVALIDATED'
PHASE2_HY_REFERENCE_FIELDS = ('phase2_hy_reference_source', 'phase2_hy_reference_status',
                              'phase2_hy_reference_reason')
XV15_LATERAL_MAST_TILT_DEG = 1.0
XV15_MAST_TILT_SOURCE = 'NASA CR-166536 p. B-16 (XV-15 lateral shaft tilt)'
PLANAR_V_SOURCE = 'TMPE Phase 2 planar model omits cross-plane flow and lateral motion'
ZERO_RATES_SOURCE = 'TMPE fixed zero-body-rate software assumption'
PRESCRIBED_RATES_ASSUMPTION = ('Constant user-prescribed body rates correct rotor airflow. '
                              'The model applies the selected attitude independently of those rates.')
SPATIAL_ROTOR_FLOW_SOURCE = 'TMPE Phase 2 wind and selected attitude/rate inputs'
BODY_VELOCITY_MODES = ('calculate', 'skip')
PHASE2_HY_MODES = ('equation', 'a31-reference', 'illustrative')
A31_HY_DISPLAY_REASON = 'A-31 reference display selected. Equation H/Y are unavailable in this mode.'
BODY_VELOCITY_SKIP_REASON = 'body-axis air-relative velocity calculation disabled by user.'
BODY_VELOCITY_REFERENCE = 'NASA CR-166536 p. 11, pp. A-5–A-7 and A-189–A-198'
PITCH_MODES = {'user': 'USER', 'nasa-trim': 'NASA TRIM ESTIMATE', 'fixed-test': 'FIXED TEST VALUE', 'off': 'OFF'}
NASA_TRIM_PITCH_STATUS = 'APPROXIMATE STEADY-TRIM ESTIMATE — NOT DYNAMIC PITCH'
NASA_TRIM_PITCH_UNAVAILABLE = 'UNAVAILABLE / INAPPLICABLE'
NASA_TRIM_VERTICAL_REASON = 'Steady-level trim is inapplicable to vertically dominated air-relative motion.'
FIXED_TEST_PITCH_STATUS = 'FIXED TEST VALUE / SOFTWARE ASSUMPTION'
PHASE2_MISSING_PITCH = 'Phase 2 pitch attitude (--transition-pitch-deg)'
PHASE2_PITCH_FIELDS = ('pitch_mode', 'pitch_mode_source', 'pitch_attitude_deg', 'pitch_attitude_status',
                       'pitch_attitude_source', 'pitch_attitude_reason', 'phase2_load_attitude_basis')
HUB_XML_INSPECTED = (
    'geometry.xml: notebooklm_geometry_recovery/item[@name=hub_{left,right}_{fs,bl,wl}_in] '
    '(unverified conversion tilt-axis datum), candidate_cg_{fs,bl,wl}_in (unverified), '
    'geometry/wing/span and pylon_spindle/butt_line_{left,right} (tilt-axis spacing); '
    'mass.xml: cg[@name=nominal_fuselage_station]; '
    'inertia.xml: moments_of_inertia/centre_of_gravity/@station_in (CG station only)'
)
HUB_GEOMETRY_NEEDED = (
    'Signed left and right hub x/y/z in forward/right/down body axes from the aircraft CG '
    'at the evaluated mast angles, or matched CG and shaft-pivot FS/BL/WL plus verified '
    'pivot-to-hub mast geometry'
)
WIND_MAST_AZIMUTH_SOURCE = 'NASA CR-166536 pp. A-17–A-20, atan2(V_HM, U_HM) in the local rotor frame'
WIND_MAST_FORCE_SOURCE = 'NASA CR-166536 pp. A-30–A-31, Section 9'
MAST_FORCE_ROTATION_SOURCE = 'NASA CR-166536 p. A-31, Section 10'
H_BAR_BLOCKER = ('H-bar inflow coefficient C₁R/L (dimensionless, NASA CR-166536 p. A-30, Section 9)')
IN_PLANE_STATE_FIELDS = (
    ('lift_slope_per_rad', 'effective blade lift slope a', 'p. A-20'),
    ('cs0', 'blade-pitch constant CS0', 'p. A-21'),
    ('cs1', 'blade-pitch constant CS1', 'p. A-21'),
    ('cs2', 'blade-pitch constant CS2', 'p. A-21'),
    ('cc1', 'blade-pitch constant CC1', 'p. A-21'),
    ('cc2', 'blade-pitch constant CC2', 'p. A-21'),
    ('profile_drag_factor', 'effective profile drag factor Cdf', 'p. A-22'),
    ('induced_inflow', 'induced inflow ratio lambda_i', 'Fig. A1-3, pp. A-24–A-25'),
    ('inflow_distribution', 'inflow distribution factor K', 'p. A-29'),
    ('coning_rad', 'operating coning a0', 'p. A-22'),
    ('longitudinal_flap_rad', 'wind-mast longitudinal flapping a-bar1', 'pp. A-22–A-28'),
    ('lateral_flap_rad', 'wind-mast lateral flapping b-bar1', 'pp. A-22–A-28'),
    ('lateral_cyclic_mast_rad', 'mast-axis lateral cyclic A1', 'p. A-21'),
    ('longitudinal_cyclic_mast_rad', 'mast-axis longitudinal cyclic B1', 'p. A-21'),
)
HOVER_CT_SOURCE = 'NASA CR-177436 List of Symbols pp. xiv–xvi and §7.1, Figs. 7.1–7.3, pp. 50–54'
HOVER_CT_COMPARISON_SOURCE = 'NASA CR-177436 §7.1, p. 53, original metal-blade isolated hover tests'
HOVER_CT_ALTERNATING_LOAD_ONSET = .0161
HOVER_CT_SUGGESTED_MAXIMUM = .0165
HOVER_CT_COVERAGE = (
    'Isolated full-scale baseline metal rotor hover tests. Figure 7.3 uses blade pitch at 0.75R. '
    'Figure 7.3 Ames run averages 582.8–586.2 rpm and tip Mach 0.688–0.691. '
    'The separate WPAFB whirl-tower comparison includes a 740 ft/s tip-speed series.'
)
HOVER_CT_LIMITATION = (
    'Ames recorded collective is suitable for curve shape only, per p. 53. '
    'The WPAFB pitch comparison is uncorrected for tower blockage and differs by about 4°. '
    'TMPE lacks a verified pilot-command-to-0.75R pitch mapping and matched test setup, so has no supported pitch interval. '
    'Installed climb and transition are outside the isolated hover coverage.'
)
THRUST_CT_DEFINITION = 'NASA CR-177436 pp. xiv–xv: CT = T / [rho pi R² (unprimed shaft Omega R)²]'


def cr177436_hover_ct_comparison(ct):
    """Compare coefficients in the same convention without transferring the test limit."""
    if not isinstance(ct, (int, float)) or isinstance(ct, bool) or not math.isfinite(ct) or ct < 0:
        return 'UNAVAILABLE'
    if ct > HOVER_CT_SUGGESTED_MAXIMUM:
        return 'ABOVE SUGGESTED HOVER MAXIMUM'
    if ct > HOVER_CT_ALTERNATING_LOAD_ONSET:
        return 'ABOVE REPORTED ALTERNATING-LOAD ONSET'
    return 'AT OR BELOW REPORTED ALTERNATING-LOAD ONSET'


def transition_thrust_coefficient_audit(takeoff):
    """Identify the selected Phase 1 CT and the separate hover-data availability."""
    audit = dict(cr177436_hover_ct_status='UNAVAILABLE',
                 cr177436_hover_ct_coverage_status='OUTSIDE DOCUMENTED TEST CONDITIONS',
                 cr177436_hover_ct_source=HOVER_CT_SOURCE,
                 cr177436_hover_ct_data_kind='PUBLISHED PLOTS; no graph-digitized values used',
                 cr177436_hover_ct_coverage=HOVER_CT_COVERAGE,
                 cr177436_hover_ct_limitation=HOVER_CT_LIMITATION,
                 cr177436_ct_alternating_load_onset=HOVER_CT_ALTERNATING_LOAD_ONSET,
                 cr177436_ct_suggested_hover_maximum=HOVER_CT_SUGGESTED_MAXIMUM,
                 cr177436_ct_comparison_source=HOVER_CT_COMPARISON_SOURCE,
                 cr177436_ct_comparison_scope='Coefficient convention comparison only. Test limits do not establish installed takeoff or transition capability.',
                 thrust_coefficient_definition=THRUST_CT_DEFINITION,
                 selected_ct_application='Phase 1 model. Phase 2 holds its modeled axial thrust for the demonstration.')
    for side in ('left', 'right'):
        rotor = takeoff[side]
        bounds = rotor.get('pitch_bounds') or {}
        pitch = rotor.get('theta_deg')
        ct = rotor.get('thrust_coefficient')
        audit.update({f'{side}_{key}': value for key, value in (
            ('cr177436_hover_ct', None),
            ('cr177436_hover_thrust_n', None),
            ('collective_input_deg', pitch),
            ('collective_input_status', 'PROVIDED' if pitch is not None else 'UNAVAILABLE'),
            ('collective_input_source', 'TMPE pilot collective command; blade angle at 0.75R unverified'),
            ('thrust_coefficient', ct),
            ('cr177436_ct_comparison_status', cr177436_hover_ct_comparison(ct)),
            ('ct_status', rotor.get('ct_status', 'UNAVAILABLE')),
            ('ct_data_kind', rotor.get('ct_data_kind', 'UNAVAILABLE')),
            ('ct_source', rotor.get('source') if 'ct_status' in rotor else None),
            ('ct_reason', rotor.get('ct_reason', rotor['reason'])),
            ('ct_condition', rotor.get('condition')),
            ('rotor_configuration_source', rotor.get('configuration_source')),
            ('ct_pitch_min_deg', bounds.get('minimum_deg')),
            ('ct_pitch_max_deg', bounds.get('maximum_deg')),
            ('ct_pitch_bounds_basis', bounds.get('basis')),
            ('ct_pitch_bounds_source', bounds.get('source')),
        )})
    return audit


def transition_environment_audit(environment):
    fields = dict(air_density_kg_m3=environment.air_density, wind_speed_mps=environment.windspeed,
                  wind_from_deg=environment.winddirection, temperature_c=environment.temperature)
    for name, key, value in (
        ('air_density', 'air_density', environment.air_density),
        ('wind_speed', 'windspeed', environment.windspeed),
        ('wind_from', 'winddirection', environment.winddirection),
        ('temperature', 'temperature', environment.temperature),
    ):
        status = getattr(environment, 'input_statuses', {}).get(key, 'SCENARIO INPUT')
        fields[f'{name}_status'] = status if value is not None else 'UNAVAILABLE'
        fields[f'{name}_source'] = 'TMPE CLI prompt default' if status == 'DEFAULTED' else 'TMPE environment scenario input'
    return fields


def transition_body_rotation(state):
    """Rotate heading-aligned level forward/right/down into body axes."""
    if state.pitch_attitude_deg is None:
        return None
    return world_to_body_matrix(AircraftState(roll=math.radians(state.roll_attitude_deg or 0.0),
                                               pitch=math.radians(state.pitch_attitude_deg)))


def transition_ground_velocity(state):
    return state.forward_velocity_mps, state.lateral_velocity_mps, -state.vertical_velocity_mps


def transition_flow_vectors(state, environment):
    """Aircraft ground, wind, and aircraft air-relative velocities in level forward/right/down axes."""
    ground = transition_ground_velocity(state)
    wind_inputs = tuple(map(rotor_input_number, (state.heading_deg, environment.windspeed,
                                               environment.winddirection)))
    unknown = (None, None, None)
    if None in wind_inputs or environment.windspeed < 0:
        return ground, unknown, unknown
    relative_heading = (environment.winddirection % 360) - (state.heading_deg % 360)
    wind = wind_velocity_ned(environment.windspeed, relative_heading)
    air = (unknown if any(rotor_input_number(value) is None for value in ground) else
           tuple(value - wind_component for value, wind_component in zip(ground, wind)))
    return ground, wind, air


def transition_relative_velocity(state, environment):
    ground, _, air = transition_flow_vectors(state, environment)
    return ground, air


def select_transition_pitch(mode, user_value, fixed_test_value):
    """Resolve explicit pitch settings and keep the legacy user-pitch flag."""
    if isinstance(mode, str):
        mode = mode.lower()
    if mode is None:
        mode = 'user' if user_value is not None else 'fixed-test' if fixed_test_value is not None else 'off'
    if not isinstance(mode, str) or mode not in PITCH_MODES:
        raise ValueError('Phase 2 pitch mode must be user, nasa-trim, fixed-test or off')
    for input_mode, value, flag in (('user', user_value, '--transition-pitch-deg'),
                                    ('fixed-test', fixed_test_value, '--transition-fixed-test-pitch-deg')):
        if mode == input_mode:
            if value is None:
                raise ValueError(f'Phase 2 pitch mode {mode} requires {flag}')
            if rotor_input_number(value) is None:
                raise ValueError(f'{flag} must be finite')
        elif value is not None:
            raise ValueError(f'{flag} applies only to Phase 2 pitch mode {input_mode}')
    return mode, user_value if mode == 'user' else fixed_test_value


def phase2_trim_airflow(state, environment):
    _, air = transition_relative_velocity(state, environment)
    if any(rotor_input_number(value) is None for value in air):
        return None, 'Steady-level trim requires finite air-relative velocity from ground velocity and wind.'
    forward, right, down = air
    if abs(down) > math.hypot(forward, right):
        return air, NASA_TRIM_VERTICAL_REASON
    if abs(down) > FLOW_EPS_MPS:
        return air, 'Steady-level trim requires level air-relative motion.'
    if forward < -FLOW_EPS_MPS:
        return air, 'Backward air-relative motion is outside the NASA steady forward-flight chart.'
    if abs(right) > FLOW_EPS_MPS:
        return air, 'Steady-level trim requires air-relative motion aligned with aircraft heading.'
    if (state.roll_attitude_deg or 0) != 0 or any(rate != 0 for rate in state.body_rates_rad_s):
        return air, 'TMPE steady-trim lookup requires level roll and zero body rates.'
    return air, ''


def phase2_pitch_audit(state, environment, mode, constant_pitch, *, explicit=True, preflight_reason='', trim_start=None):
    if mode == 'user':
        return dict(pitch_attitude_deg=constant_pitch, pitch_attitude_status='USER-PRESCRIBED',
                    pitch_attitude_source='Phase 2 user pitch input (--transition-pitch-deg)', pitch_attitude_reason='',
                    phase2_load_attitude_basis='ILLUSTRATIVE / UNVALIDATED — user-prescribed pitch assumed constant')
    if mode == 'fixed-test':
        return dict(pitch_attitude_deg=constant_pitch, pitch_attitude_status=FIXED_TEST_PITCH_STATUS,
                    pitch_attitude_source='Phase 2 constant test input (--transition-fixed-test-pitch-deg)',
                    pitch_attitude_reason='',
                    phase2_load_attitude_basis='ILLUSTRATIVE / UNVALIDATED — fixed software-test pitch')
    if mode == 'off':
        return dict(pitch_attitude_deg=None, pitch_attitude_status='UNAVAILABLE', pitch_attitude_source='Pitch mode OFF',
                    pitch_attitude_reason=('Phase 2 pitch mode OFF leaves pitch unavailable' if explicit else
                                           PHASE2_MISSING_PITCH))

    row = dict(pitch_attitude_deg=None, pitch_attitude_status=NASA_TRIM_PITCH_UNAVAILABLE,
               pitch_attitude_source=XV15_TRIM_PITCH['TRIM_PITCH_SOURCE'],
               pitch_trim_conditions=XV15_TRIM_PITCH['TRIM_PITCH_CONDITIONS'],
               pitch_trim_uncertainty=XV15_TRIM_PITCH['TRIM_PITCH_UNCERTAINTY'],
               pitch_trim_airspeed_kt=None, pitch_trim_nacelle_deg=None, pitch_trim_rejected_speed_kt=None)
    if preflight_reason and preflight_reason != NASA_TRIM_VERTICAL_REASON:
        row['pitch_attitude_reason'] = 'Phase 2 start rejected before NASA trim lookup.'
        return row
    air, reason = phase2_trim_airflow(state, environment)
    if reason:
        if air is not None:
            row['pitch_trim_rejected_speed_kt'] = rotor_input_number(math.hypot(*air) / XV15_TRIM_PITCH['MPS_PER_KNOT'])
        row['pitch_attitude_reason'] = reason
        return row
    speed = max(0.0, air[0]) / XV15_TRIM_PITCH['MPS_PER_KNOT']
    left, right = state.left_nacelle_angle_deg, state.right_nacelle_angle_deg
    nacelle = left if left == right else None
    if nacelle is None:
        pitch, reason = None, 'NASA trim estimate requires a common left/right nacelle angle.'
    elif trim_start is not None:
        if (speed, nacelle) == (trim_start['pitch_trim_airspeed_kt'], trim_start['pitch_trim_nacelle_deg']):
            return trim_start.copy()
        if trim_start['pitch_attitude_deg'] is None:
            pitch, reason = None, trim_start['pitch_attitude_reason']
        else:
            pitch, reason = None, 'The initial steady-trim point changed. Prescribe pitch for changing flight conditions.'
    else:
        reason = XV15_TRIM_PITCH['trim_pitch_coverage_reason'](speed, nacelle)
        pitch = None
        if not reason:
            pitch, reason = XV15_TRIM_PITCH['estimate_trim_pitch'](speed, nacelle)
    row.update(pitch_attitude_deg=pitch, pitch_attitude_reason=reason)
    if pitch is not None:
        row.update(pitch_attitude_status=NASA_TRIM_PITCH_STATUS, pitch_trim_airspeed_kt=speed, pitch_trim_nacelle_deg=nacelle,
                   phase2_load_attitude_basis='UNVALIDATED — approximate steady-trim pitch at the initial condition')
    return row


def transition_body_air_velocity(state, air):
    if None in air:
        return None, None, None
    rotation = transition_body_rotation(state)
    if rotation is not None:
        return transform(rotation, air)
    # At level roll, the rightward component is independent of pitch.
    return None, air[1] if state.roll_attitude_deg in (0, None) else None, None


def transition_body_velocity_audit(body, reason='', pitch_source=''):
    status = ('UNAVAILABLE' if body == (None, None, None) else
              'PARTIAL' if None in body else 'CALCULATED')
    row = dict(body_velocity_status=status, body_velocity_reason=reason)
    for axis, value in zip('uvw', body):
        row[f'body_{axis}_mps'] = value
        row[f'body_{axis}_status'] = 'CALCULATED' if value is not None else 'UNAVAILABLE'
        source = 'Phase 2 ground velocity minus wind, rotated by the selected attitude'
        if pitch_source and body[0] is not None:
            source += ' | ' + pitch_source
        row[f'body_{axis}_source'] = reason if reason == BODY_VELOCITY_SKIP_REASON else source
    return row


def skipped_transition_rotor_audit():
    fields = {}
    for side in ('left', 'right'):
        for quantity in ('hub_velocity', 'hub_velocity_body', 'advance_ratio', 'in_plane_lambda_zero', 'wind_azimuth',
                         'in_plane_induced_convergence', 'in_plane_induced_inflow', 'in_plane_induced_velocity_mps',
                         'in_plane_total_inflow', 'rotor_h_bar_n', 'rotor_y_bar_n', 'rotor_h', 'rotor_y',
                         'force_coefficient'):
            fields[f'{side}_{quantity}_status'] = 'UNAVAILABLE'
            fields[f'{side}_{quantity}_reason'] = BODY_VELOCITY_SKIP_REASON
        for quantity in ('in_plane_lambda_zero', 'wind_azimuth_rad', 'in_plane_induced_inflow',
                         'in_plane_induced_velocity_mps', 'in_plane_total_inflow', 'rotor_h_bar_n', 'rotor_y_bar_n',
                         'rotor_h_n', 'rotor_y_n'):
            fields[f'{side}_{quantity}'] = None
        fields[f'mu_{side}'] = fields[f'c_rf_{side}'] = None
    return fields


XV15_GTRS_ROTOR_GEOMETRY = (25, 3, 14 / 12, -15, 2.5)  # CR-166536 pp. B-16–B-17.


def xv15_gtrs_blade_inputs(aircraft):
    """Load two-report defaults for the project's nominal XV-15 rotor."""
    geometry = (aircraft.rotor_diameter_ft, aircraft.rotor_blades_per_hub, aircraft.blade_chord_ft,
                aircraft.rotor_delta3_deg, aircraft.rotor_precone_deg)
    if not all(value is not None and math.isclose(value, nominal, rel_tol=1e-12)
               for value, nominal in zip(geometry, XV15_GTRS_ROTOR_GEOMETRY)):
        return None
    values, provenance = XV15_HY_BLADE['xv15_hy_blade_inputs']()
    return XV15InPlaneState(source='NASA CR-166536 and CR-166537 XV-15 rotor inputs',
                            geometric_twist_stations=XV15_HY_BLADE['xv15_hy_geometric_twist_stations'](),
                            report_input_sources=provenance, **values)


def transition_operating_rpm(aircraft):
    rpm = rotor_input_number(aircraft.hover_rotor_rpm, positive=True)
    source = getattr(aircraft, 'scenario_rotor_rpm_source', None)
    status = ('UNAVAILABLE' if rpm is None else 'USER-SUPPLIED / HELD FIXED' if source else HELD_HOVER_RPM_STATUS)
    return rpm, source or f'rotor.xml: {HOVER_RPM_XML_PATH}', status


def transition_rotor_inputs(state, aircraft, *, illustrative=False, takeoff=None, environment=None,
                            use_phase1_thrust=False, body_velocity_mode='calculate'):
    """Build local air-relative inputs and preserve the axial-load provenance."""
    planar = environment is None
    source = 'TMPE Phase 2 planar state' if planar else SPATIAL_ROTOR_FLOW_SOURCE
    rpm, rpm_source, rpm_status = transition_operating_rpm(aircraft)
    if rpm_status == HELD_HOVER_RPM_STATUS:
        rpm_source += ' (NASA TM-X-62407 Table 4.5, held through Phase 2)'
        assumptions = 'Operating RPM is held at the accepted XML design-hover value.'
    else:
        assumptions = 'User-supplied operating RPM is held fixed.' if rpm is not None else ''
    if use_phase1_thrust:
        assumptions += ' Per-rotor axial T is held at the Phase 1 value for diagnostics or the force demonstration.'
    if body_velocity_mode == 'skip':
        body_velocity = (None, None, None)
        assumptions += ' ' + BODY_VELOCITY_SKIP_REASON
    elif planar:
        body_velocity = (None, 0.0, None)
        assumptions += ' Planar demonstration omits cross-plane wind.'
    else:
        _, air = transition_relative_velocity(state, environment)
        body_velocity = transition_body_air_velocity(state, air)
        if state.roll_attitude_deg is None:
            assumptions += ' Roll is held at zero for the airflow projection.'
    in_plane_force = None
    in_plane_source = 'TMPE Phase 1 rotor outputs supply axial thrust only'
    if illustrative and body_velocity_mode == 'calculate':
        in_plane_force = 0.0
        in_plane_source = '--illustrative-rotor-flow'
        assumptions += ' H = Y = 0 for each rotor.'
    blade_inputs = xv15_gtrs_blade_inputs(aircraft)

    def operating_point(side, thrust_n):
        phase1 = takeoff[side] if takeoff is not None else {}
        thrust_source = phase1.get('source') or phase1.get('reason')
        t_status = ILLUSTRATIVE_CALCULATION
        t_source = ('Held Phase 1 axial thrust' + (f' ({thrust_source})' if thrust_source else '')
                    if use_phase1_thrust else 'Requires installed per-rotor axial T at the evaluated Phase 2 point')
        return XV15RotorOperatingPoint(
            rpm, thrust_n if use_phase1_thrust else None, in_plane_force, in_plane_force,
            rpm_source=rpm_source, rpm_status=rpm_status,
            t_source=t_source,
            t_status=t_status,
            in_plane_force_source=in_plane_source, in_plane_force_status='ASSUMED',
            in_plane_state=blade_inputs,
        )

    inputs = XV15RotorInputs(
        source,
        body_velocity_mps=body_velocity, body_rates_rad_s=state.body_rates_rad_s,
        lateral_mast_tilt_deg=XV15_LATERAL_MAST_TILT_DEG,
        lateral_mast_tilt_source=XV15_MAST_TILT_SOURCE,
        left=operating_point('left', state.left_proprotor_thrust_n),
        right=operating_point('right', state.right_proprotor_thrust_n),
        assumptions=assumptions, planar_kinematics=planar and body_velocity_mode == 'calculate',
    )
    return transition_rotor_rate_inputs(inputs, state)


def apply_phase2_hy_reference(reference, rotor_inputs, state, environment, mast_angles, row, takeoff):
    """Select reference assumptions only after matching every supplied condition."""
    source = f'{ILLUSTRATIVE_HY_SOURCE} | {reference["source"]} ({reference["path"]})'
    audit = dict(zip(PHASE2_HY_REFERENCE_FIELDS, (source, 'MISMATCH', '')))
    if not isinstance(rotor_inputs, XV15RotorInputs):
        audit['phase2_hy_reference_reason'] = 'Requires per-rotor inputs, or the built-in Phase 2 rotor input path'
        return rotor_inputs, audit

    matches_reference = XV15_HY_INPUTS['matches_reference']
    height = rotor_input_number(state.height_agl_m)
    ground = rotor_input_number(environment.altitude)
    actual_condition = dict(body_velocity_mps=rotor_inputs.body_velocity_mps,
                            body_rates_rad_s=rotor_inputs.body_rates_rad_s, mast_angles_deg=mast_angles,
                            air_density_kg_m3=environment.air_density, temperature_c=environment.temperature,
                            height_agl_m=height, altitude_msl_m=None if None in (height, ground) else height + ground,
                            mass_kg=None if takeoff is None else takeoff.get('takeoff_mass_kg'),
                            flap_deg=row.get('flap_deg'), flaperon_deg=row.get('flaperon_deg'))

    def condition_text(value):
        if isinstance(value, (tuple, list)):
            return '(' + ', '.join(condition_text(item) for item in value) + ')'
        number = rotor_input_number(value)
        return 'unavailable' if number is None else f'{number:.8g}'

    mismatches = [f'{field} — {condition_text(actual_condition[field])} (reference {condition_text(expected)})'
                  for field, expected in reference['condition'].items()
                  if not matches_reference(actual_condition[field], expected)]
    selected_rotors = {}
    applied = []
    for side, values in reference['rotors'].items():
        point = getattr(rotor_inputs, side)
        point_state = point.in_plane_state or XV15InPlaneState()
        point_fields = {}
        for reference_key, field, status, field_source in (
            ('rpm', 'rpm', 'rpm_status', 'rpm_source'),
            ('thrust_n', 't_n', 't_status', 't_source'),
        ):
            if reference_key not in values:
                continue
            current = rotor_input_number(getattr(point, field), positive=field == 'rpm')
            expected = values[reference_key]
            provenance = getattr(point, status)
            if current is None or illustrative_rotor_status(provenance) or provenance == HELD_HOVER_RPM_STATUS:
                point_fields.update({field: expected, status: ASSUMED_REFERENCE_INPUT, field_source: source})
                applied.append(f'{side} {reference_key}')
            elif not matches_reference(current, expected):
                mismatches.append(f'{side} sourced {reference_key} is {current}, reference {expected}')

        state_fields = {}
        for field, expected in (values.get('blade_configuration', {}) | values.get('operating', {})).items():
            current = getattr(point_state, field) if point_state.source else None
            if current is None:
                state_fields[field] = expected
                applied.append(f'{side} {field}')
            elif not matches_reference(current, expected):
                mismatches.append(f'{side} supplied {field} is {current}, reference {expected}')

        if state_fields or point_fields:
            updated_state = replace(point_state, **state_fields, source=point_state.source or source,
                                    reference_assumed_fields=tuple(state_fields), reference_input_source=source)
            selected_rotors[side] = replace(point, **point_fields, in_plane_state=updated_state, reference_assumed=True)

    if mismatches:
        audit['phase2_hy_reference_reason'] = ' | '.join(mismatches)
        return rotor_inputs, audit
    audit['phase2_hy_reference_status'] = 'MATCHED / ASSUMED INPUTS APPLIED' if applied else 'MATCHED / SOURCED INPUTS RETAINED'
    audit['phase2_hy_reference_reason'] = ' | '.join(applied)
    return replace(rotor_inputs, **selected_rotors), audit


def rotor_solidity(blades, chord_m, radius_m):
    """Geometric solidity, CR-166536 p. A-16."""
    blades, chord_m, radius_m = (rotor_input_number(v, positive=True) for v in (blades, chord_m, radius_m))
    if None not in (blades, chord_m, radius_m):
        return rotor_input_number(blades * chord_m / (math.pi * radius_m), positive=True)
    return None


def speed_of_sound_mps(temperature_c):
    """Calorically perfect dry air. Input degrees Celsius, output m/s."""
    temperature_c = rotor_input_number(temperature_c)
    if temperature_c is not None and temperature_c > -273.15:
        return rotor_input_number(math.sqrt(1.4 * 287.05 * (temperature_c + 273.15)), positive=True)
    return None


def in_plane_input_provenance(state, field):
    if field in state.reference_assumed_fields:
        return ASSUMED_REFERENCE_INPUT, state.reference_input_source
    for input_field, input_source in state.report_input_sources:
        if field == input_field:
            return 'NASA-SOURCED', input_source
    status = 'PROVIDED / ASSUMPTIONS' if state.assumptions else 'PROVIDED'
    return status, state.source.strip() if isinstance(state.source, str) else ''


XV15_BLADE_DRAG_INPUTS = (
    ('blade_drag_delta0', 'blade drag delta_0', '1'),
    ('blade_drag_delta1_per_rad', 'blade drag delta_1', '1/rad'),
    ('blade_drag_delta2_per_rad2', 'blade drag delta_2', '1/rad^2'),
    ('cdmax', 'CDMAX', '1'), ('cdalph', 'CDALPH', '1'), ('cdlim', 'CDLIM', '1'),
    ('cdmach', 'CDMACH', '1'), ('cdfact', 'CDFACT', '1'),
)


def xv15_blade_drag(delta0, delta1, delta2, cdmax, cdalph, cdlim, cdmach, cdfact, alpha, mach):
    """Evaluate the effective blade drag in CR-166536 p. A-22."""
    # CDLIM is the positive onset Mach. The negative CDRISE at the CR-166537
    # A-31 trim point distinguishes subtraction from addition.
    correction = rotor_input_number(cdalph * alpha + cdfact * (max(mach, cdmach) - cdlim))
    if correction is not None:
        raw_drag = rotor_input_number(delta0 + alpha * (delta1 + alpha * delta2) + max(0, correction))
        if raw_drag is not None:
            return min(cdmax, raw_drag)
    return None


def calculate_xv15_blade_performance(state, *, mu, tip_mach, mast_angle_deg, density, radius, tip_speed,
                                    solidity, blade_count, thrust_n, omega_effective, precone_rad,
                                    precone_source, reference_assumed=False):
    """Evaluate the A-20–A-22 operating values in SI from sourced inputs."""
    state = state if state is not None else XV15InPlaneState()
    source = state.source.strip() if isinstance(state.source, str) else ''
    audit = {}
    derived = {}
    density, radius, tip_speed, solidity, blade_count, omega_effective = (
        rotor_input_number(value, positive=True)
        for value in (density, radius, tip_speed, solidity, blade_count, omega_effective)
    )
    mu, tip_mach, mast_angle_deg, thrust_n = map(rotor_input_number, (mu, tip_mach, mast_angle_deg, thrust_n))
    mu = mu if mu is not None and mu >= 0 else None
    tip_mach = tip_mach if tip_mach is not None and tip_mach >= 0 else None
    mast_angle_deg = mast_angle_deg if mast_angle_deg is not None and 0 <= mast_angle_deg <= 90 else None

    def record(key, value, units, basis, reason='', status='CALCULATED'):
        key = f'in_plane_{key}'
        audit[key] = value
        audit[f'{key}_units'] = units
        audit[f'{key}_status'] = status if value is not None else 'UNAVAILABLE'
        audit[f'{key}_source'] = basis
        audit[f'{key}_reason'] = reason if value is None else ''
        return value

    def supplied(key, value, units, page, *, positive=False, nonnegative=False, state_field=None):
        number = rotor_input_number(value, positive=positive)
        if nonnegative and number is not None and number < 0:
            number = None
        status, input_source = in_plane_input_provenance(state, state_field or key)
        basis = f'NASA CR-166536 {page}' + (f' | {input_source}' if input_source else '')
        reason = f'Requires a finite sourced {key}' if number is None else f'Requires provenance for {key}'
        return record(key, number if source else None, units, basis, reason, status)

    def calculate(key, units, equation, inputs, formula, *, positive=False, nonnegative=False,
                  invalid='Formula result is nonfinite or outside its domain'):
        missing = ', '.join(label for label, value in inputs if value is None)
        value = None
        if not missing:
            try:
                value = rotor_input_number(formula(*(value for _, value in inputs)), positive=positive)
            except ArithmeticError:
                pass
        if nonnegative and value is not None and value < 0:
            value = None
        return record(key, value, units, f'NASA CR-166536 {equation}',
                      f'Missing or invalid: {missing}' if missing else invalid,
                      ASSUMED_REFERENCE_CALCULATION if reference_assumed else 'CALCULATED')

    def select(field, calculated, *, positive=False, nonnegative=False):
        provided = rotor_input_number(getattr(state, field), positive=positive) if source else None
        if nonnegative and provided is not None and provided < 0:
            provided = None
        if provided is not None:
            return provided
        if calculated is not None:
            derived[field] = calculated
        return calculated

    # A-15 and A-20: DN' = pi R^4, DN = rho Omega-prime^2 DN'.
    dn = calculate('dn_n', 'N', 'pp. A-15, A-20, DN = rho pi R^2 (Omega prime R)^2',
                   (('air density rho', density), ('rotor radius R', radius), ('effective tip speed', tip_speed)),
                   lambda rho, r, speed: rho * math.pi * r * r * speed * speed, positive=True)
    lift_coefficients = tuple(
        (f'sourced blade lift a{n}', supplied(f'blade_lift_a{n}', getattr(state, f'blade_lift_a{n}'),
                                             '1/rad', 'pp. A-9, A-20'))
        for n in range(3)
    )

    def effective_lift_slope(a0, a1, a2, advance_ratio, mach, beta_deg):
        # A-20 places sin(beta_m) outside the squared Mach term.
        mach_at_75_percent = .75 * mach
        radicand = 1 - mach_at_75_percent * mach_at_75_percent * math.sin(math.radians(beta_deg))
        if radicand > 0:
            return (a0 + advance_ratio * (a1 - a2 * advance_ratio)) / math.sqrt(radicand)
        return None

    calculated_lift = calculate('derived_lift_slope_per_rad', '1/rad', 'p. A-20, effective lift slope a_R',
                                (*lift_coefficients, ('advance ratio mu', mu), ('tip Mach', tip_mach),
                                 ('mast angle beta_m', mast_angle_deg)), effective_lift_slope, positive=True,
                                invalid='Compressibility radicand and effective lift slope must be finite and positive')
    lift_slope = select('lift_slope_per_rad', calculated_lift, positive=True)
    # A-21: Q6 = sigma a_R DN / 2. Fig. A1-3 uses T / DN for its C_T.
    calculate('q6_n', 'N', 'p. A-21, Q6 = sigma a_R DN / 2',
              (('solidity sigma', solidity), ('effective lift slope a_R', lift_slope), ('DN', dn)),
              lambda sigma, slope, force: .5 * sigma * slope * force, positive=True)
    ct = calculate('cr166536_ct', '1', 'Fig. A1-3, p. A-24, C_T = T / DN',
                   (('axial thrust T', thrust_n), ('DN', dn)), lambda thrust, force: thrust / force)
    calculate('cr166536_ct_over_sigma', '1', 'pp. A-9, A-16, A-24, C_T divided by geometric solidity',
              (('CR-166536 C_T', ct), ('positive solidity sigma', rotor_input_number(solidity, positive=True))),
              lambda coefficient, sigma: coefficient / sigma)
    alpha_r = calculate('blade_alpha_r_rad', 'rad', 'p. A-21, alpha_r = 7 C_T / (sigma a_R)',
                        (('CR-166536 C_T', ct), ('solidity sigma', solidity), ('effective lift slope a_R', lift_slope)),
                        lambda coefficient, sigma, slope: 7 * coefficient / (sigma * slope))

    theta = supplied('root_collective_rad', state.root_collective_rad, 'rad', 'pp. A-7, A-21')
    center = supplied('rotor_center_pitch_rad', state.rotor_center_pitch_rad, 'rad', 'p. A-15')
    zero_lift = supplied('zero_lift_angle_rad', state.zero_lift_angle_rad, 'rad', 'pp. A-9, A-15')
    calculated_twist = {}
    twist_reason = 'UNRESOLVED: requires radial twist stations, rotor-center pitch and blade zero-lift angle'
    stations = state.twist_stations
    twist_status, twist_source = in_plane_input_provenance(state, 'twist_stations')
    if stations is None and state.geometric_twist_stations is not None:
        segments = supplied('twist_active_segments', state.twist_active_segments, '1', 'pp. A-15, B-16', positive=True)
        twist_reason = 'UNRESOLVED: requires the active aerodynamic blade-segment count (dimensionless, A-15)'
        if segments is not None and int(segments) == segments and segments < len(state.geometric_twist_stations):
            stations = state.geometric_twist_stations[:int(segments) + 1]
            twist_status, segment_source = in_plane_input_provenance(state, 'twist_active_segments')
            twist_source = 'NASA CR-166536 p. B-16 | ' + segment_source
    if source and stations is not None and None not in (center, zero_lift):
        try:
            calculated_twist = XV15_HY_BLADE['calculate_blade_twist_terms'](stations, center, zero_lift)
        except (TypeError, ValueError, ArithmeticError) as exc:
            twist_reason = str(exc)
    for n in range(4):
        field = f'twist_terms_n{n}'
        terms = getattr(state, field)
        if not isinstance(terms, (tuple, list)) or len(terms) != 4:
            terms = calculated_twist.get(field, (None,) * 4)
            twist_inputs = tuple(
                (f'TW{index}_{n}', record(f'tw{index}_{n}', rotor_input_number(value), '1',
                                         'NASA CR-166536 pp. A-14–A-15' + (f' | {twist_source}' if twist_source else ''),
                                         reason=twist_reason,
                                         status=ASSUMED_REFERENCE_CALCULATION if twist_status == ASSUMED_REFERENCE_INPUT else 'CALCULATED'))
                for index, value in enumerate(terms, 1))
        else:
            twist_inputs = tuple((f'TW{index}_{n}', supplied(f'tw{index}_{n}', value, '1', 'pp. A-14–A-15',
                                                           state_field=field))
                                 for index, value in enumerate(terms, 1))
        pitch_inputs = (*twist_inputs, ('root collective theta_0', theta))
        # A-21: compute CSn and CCn from the four twist-integral terms and root pitch.
        cs = calculate(f'derived_cs{n}', '1', 'p. A-21, blade-pitch constant CSn', pitch_inputs,
                       lambda tw1, tw2, tw3, tw4, collective: ((tw1 - tw3) * math.sin(collective)
                                                              + (tw2 + tw4) * math.cos(collective)))
        if n < 3:
            select(f'cs{n}', cs)
        cc = calculate(f'derived_cc{n}', '1', 'p. A-21, blade-pitch constant CCn', pitch_inputs,
                       lambda tw1, tw2, tw3, tw4, collective: (-(tw2 + tw4) * math.sin(collective)
                                                              + (tw1 - tw3) * math.cos(collective)))
        if n in (1, 2):
            select(f'cc{n}', cc)

    drag_coefficients = tuple(
        (label, supplied(field, getattr(state, field), units, 'pp. A-9, A-22', nonnegative=field == 'cdmax'))
        for field, label, units in XV15_BLADE_DRAG_INPUTS
    )
    cd = calculate('blade_cd', '1', 'p. A-22, blade drag Cd',
                   (*drag_coefficients, ('blade alpha_r', alpha_r), ('tip Mach', tip_mach)),
                   xv15_blade_drag, nonnegative=True)
    cdf = calculate('derived_cdf', '1', 'p. A-22, Cdf = Cd / (n_b a_R)',
                    (('blade drag Cd', cd), ('blade count n_b', blade_count), ('effective lift slope a_R', lift_slope)),
                    lambda drag, blades, slope: drag / (blades * slope), nonnegative=True)
    select('profile_drag_factor', cdf, nonnegative=True)

    inertia = supplied('blade_flapping_inertia_kg_m2', state.blade_flapping_inertia_kg_m2, 'kg m^2',
                       'pp. A-8, A-22', positive=True)
    spring = supplied('coning_hub_spring_nm_per_rad', state.coning_hub_spring_nm_per_rad, 'N m/rad',
                      'pp. A-8, A-22', nonnegative=True)
    explicit_precone = rotor_input_number(state.precone_rad) if source else None
    if explicit_precone is not None:
        precone = supplied('precone_rad', explicit_precone, 'rad', 'pp. A-9, A-22')
    else:
        precone = rotor_input_number(precone_rad) if precone_source else None
        record('precone_rad', precone, 'rad', precone_source or 'NASA CR-166536 pp. A-9, A-22',
               'Requires a sourced precone angle', 'XML-SOURCED')
    supplied('tw34_rad', state.tw34_rad, 'rad', 'p. A-22')
    # A-22 uses the effective rotor angular speed Ω′ and the coning spring K_HUB.
    coning = calculate('derived_coning_rad', 'rad', 'p. A-22, operating coning a_0',
                       (('rotor radius R', radius), ('axial thrust T', thrust_n), ('blade count n_b', blade_count),
                        ('blade flapping inertia I_b', inertia), ('coning hub spring K_HUB', spring),
                        ('precone angle', precone), ('effective angular speed Ω′', omega_effective)),
                       lambda r, thrust, blades, ib, khub, pre, omega: (
                           (.75 * r * (thrust / blades) + khub * pre) / (ib * omega * omega + khub)))
    select('coning_rad', coning)
    return derived, audit


def calculate_xv15_in_plane_forces(state, *, xi, mu, lambda_zero, p_hat, q_hat,
                                  tip_speed, radius, density, solidity, delta3_tan,
                                  derived=None, derivation_audit=None, force_status='CALCULATED',
                                  allow_illustrative_hy=False, disabled_reason=''):
    """Evaluate CR-166536 Section 9 from sourced operating inputs, then rotate by Section 10."""
    state = state if state is not None else XV15InPlaneState()
    source = state.source.strip() if isinstance(state.source, str) else ''
    audit = dict(derivation_audit or {})
    derived = derived or {}
    xi = rotor_input_number(xi)
    candidate = rotor_input_number(state.h_lambda_coefficient) if source else None
    h_coefficient = rotor_input_number(state.h_inflow_c1_per_rotor) if source else None
    if (allow_illustrative_hy or state.assumptions) and force_status != ASSUMED_REFERENCE_CALCULATION:
        force_status = ILLUSTRATIVE_CALCULATION

    def record(key, value, equation, *, status='CALCULATED', input_source='', units='1', reason=''):
        audit[key] = value
        audit[f'{key}_status'] = status if value is not None else 'UNAVAILABLE'
        audit[f'{key}_source'] = ' | '.join(filter(None, (equation, input_source)))
        audit[f'{key}_units'] = units
        audit[f'{key}_reason'] = reason if value is None else ''

    def input_detail(label, units, page):
        return f'{label} ({units}, NASA CR-166536 {page})'

    values, input_details = {}, {}
    missing = []
    for key, label, page in IN_PLANE_STATE_FIELDS:
        units = '1/rad' if key.endswith('_per_rad') else 'rad' if key.endswith('_rad') else '1'
        input_details[key] = input_detail(label, 'dimensionless' if units == '1' else units, page)
        value = rotor_input_number(getattr(state, key), positive=(key == 'lift_slope_per_rad'))
        if key == 'profile_drag_factor' and value is not None and value < 0:
            value = None
        from_state = source and value is not None
        values[key] = value if from_state else derived.get(key)
        if values[key] is None and allow_illustrative_hy:
            values[key] = ILLUSTRATIVE_HY_DEFAULTS[key]
            record(f'in_plane_{key}', values[key], '', input_source=ILLUSTRATIVE_HY_SOURCE,
                   status=ILLUSTRATIVE_ROTOR_FLOW, units=units)
            if key == 'induced_inflow':
                audit['in_plane_induced_convergence_status'] = ILLUSTRATIVE_ROTOR_FLOW
                audit['in_plane_induced_convergence_source'] = ILLUSTRATIVE_HY_SOURCE
                audit['in_plane_induced_convergence_reason'] = 'Default induced inflow used without iteration.'
        elif (from_state and key != 'induced_inflow') or f'in_plane_{key}' not in audit:
            status, input_source = in_plane_input_provenance(state, key)
            record(f'in_plane_{key}', values[key], f'NASA CR-166536 {page}', input_source=input_source,
                   status=status if from_state else force_status,
                   units=units, reason=input_details[key])
        if values[key] is None:
            missing.append(input_details[key])

    q6 = audit.get('in_plane_q6_n')
    lift_slope = values['lift_slope_per_rad']
    if q6 is None and None not in (density, radius, tip_speed, solidity, lift_slope):
        # A-20/21: DN = rho pi R² (Omega-prime R)² and Q6 = sigma a DN / 2.
        q6 = rotor_input_number(.5 * solidity * lift_slope * density * math.pi * radius**2 * tip_speed**2,
                                positive=True)
    induced = values['induced_inflow']
    inflow = rotor_input_number(lambda_zero + induced) if None not in (lambda_zero, induced) else None
    induced_velocity = (rotor_input_number(induced * tip_speed)
                        if None not in (induced, tip_speed) else None)
    cyclic_a = cyclic_b = None
    if None not in (xi, values['lateral_cyclic_mast_rad'], values['longitudinal_cyclic_mast_rad']):
        a = values['lateral_cyclic_mast_rad']
        b = values['longitudinal_cyclic_mast_rad']
        cyclic_a = rotor_input_number(a * math.cos(xi) - b * math.sin(xi))
        cyclic_b = rotor_input_number(a * math.sin(xi) + b * math.cos(xi))
    for key, value, page, units, reason in (
        ('in_plane_q6_n', q6, 'pp. A-20–A-21', 'N', 'Requires density, radius, effective tip speed, solidity and lift slope'),
        ('in_plane_total_inflow', inflow, 'Fig. A1-3, p. A-24, lambda = lambda_0 + lambda_i', '1',
         'Requires axial and induced inflow ratios'),
        ('in_plane_induced_velocity_mps', induced_velocity,
         'pp. A-20, A-24, induced ratio × effective tip speed', 'm/s',
         'Requires induced inflow ratio and effective tip speed'),
        ('in_plane_lateral_cyclic_wind_rad', cyclic_a, 'p. A-21', 'rad', 'Requires A1, B1 and wind azimuth'),
        ('in_plane_longitudinal_cyclic_wind_rad', cyclic_b, 'p. A-21', 'rad', 'Requires A1, B1 and wind azimuth'),
    ):
        if key not in audit or (audit[key] is None and value is not None):
            record(key, value, f'NASA CR-166536 {page}', units=units, reason=reason,
                   status=force_status if key in ('in_plane_total_inflow', 'in_plane_induced_velocity_mps')
                   or force_status == ASSUMED_REFERENCE_CALCULATION else 'CALCULATED')
    wind_azimuth_input = input_detail('wind azimuth ξ from nonzero mast-plane hub velocity', 'rad', 'pp. A-18–A-20')
    advance_input = input_detail('mast-plane advance ratio μ', 'dimensionless', 'p. A-20')
    axial_input = input_detail('axial hub inflow ratio λ₀', 'dimensionless', 'p. A-20')
    rate_p_input = input_detail('normalized wind-mast roll rate p-hat', 'dimensionless', 'pp. A-16–A-17')
    rate_q_input = input_detail('normalized wind-mast pitch rate q-hat', 'dimensionless', 'pp. A-16–A-17')
    coupling_input = input_detail('signed pitch-flap coupling angle δ₃', 'deg', 'pp. A-8, A-16')
    scale_inputs = (
        (density, input_detail('air density ρ', 'kg/m³', 'p. A-20')),
        (radius, input_detail('rotor radius R', 'm', 'p. A-15')),
        (tip_speed, input_detail('effective tip speed Ω′R', 'm/s', 'pp. A-16, A-20')),
        (solidity, input_detail('rotor solidity σ', 'dimensionless', 'p. A-16')),
    )
    h_bar = y_bar = None
    h_equation = 'NASA CR-166536 p. A-30, Section 9'
    flap_a = values['longitudinal_flap_rad']
    flap_rate_term = None if None in (flap_a, p_hat) else 1.5 * flap_a - p_hat
    coefficient_needed = inflow != 0 and flap_rate_term != 0
    assumed_coefficient = allow_illustrative_hy and coefficient_needed and h_coefficient is None
    if assumed_coefficient:
        h_coefficient = candidate if candidate is not None else ILLUSTRATIVE_HY_DEFAULTS['h_inflow_c1_per_rotor']
    coefficient_status, coefficient_source = in_plane_input_provenance(state, 'h_inflow_c1_per_rotor')
    record('in_plane_h_lambda_coefficient', h_coefficient, '' if assumed_coefficient else h_equation,
           status=ILLUSTRATIVE_ROTOR_FLOW if assumed_coefficient else coefficient_status,
           input_source=ILLUSTRATIVE_HY_SOURCE if assumed_coefficient else coefficient_source,
           reason=H_BAR_BLOCKER if coefficient_needed else 'The H-bar inflow term is zero.')
    if h_coefficient is None:
        audit['in_plane_h_lambda_coefficient_status'] = 'UNRESOLVED' if coefficient_needed else 'NOT REQUIRED'
    uses_candidate = assumed_coefficient and candidate is not None
    record('in_plane_h_lambda_coefficient_candidate', candidate, '',
           status=ILLUSTRATIVE_ROTOR_FLOW if uses_candidate else 'UNVERIFIED / NOT USED', input_source=source)
    audit['in_plane_h_lambda_coefficient_candidate_reason'] = (
        'The illustrative opt-in uses the legacy candidate as C₁R/L.' if uses_candidate
        else H_BAR_BLOCKER if coefficient_needed and h_coefficient is None else '')
    if coefficient_needed and h_coefficient is None:
        missing.append(H_BAR_BLOCKER)
    cs0, cs1, cs2, cc1, cc2 = (values[key] for key in ('cs0', 'cs1', 'cs2', 'cc1', 'cc2'))
    coning = values['coning_rad']
    flap_b = values['lateral_flap_rad']
    distribution = values['inflow_distribution']
    drag = values['profile_drag_factor']
    wind_mast_dependencies = (
        (q6, 'Q6'), (mu, 'μ'), (inflow, 'λ'), (induced, 'λ_i'), (p_hat, 'p-hat'), (q_hat, 'q-hat'),
        (delta3_tan, 'tan(δ3)'), (cyclic_a, 'A-bar1'), (cyclic_b, 'B-bar1'),
        (cs0, 'CS0'), (cs1, 'CS1'), (cs2, 'CS2'), (cc1, 'CC1'), (cc2, 'CC2'),
        (coning, 'operating coning'), (flap_a, 'a-bar1'), (flap_b, 'b-bar1'),
        (distribution, 'inflow distribution K'), (drag, 'Cdf'),
    )
    missing_wind_mast = [label for value, label in wind_mast_dependencies if value is None]
    first_wind_mast_blockers = ()
    if missing_wind_mast:
        first_term = missing_wind_mast[0]
        induced_input = input_details['induced_inflow']
        if (audit.get('in_plane_ground_effect_factor') is None
                and None not in (audit.get('in_plane_cr166536_ct'), audit.get('in_plane_tip_loss_factor'),
                                 mu, lambda_zero)):
            induced_input = input_detail('hub height above ground for ground-effect correction', 'm', 'p. A-23')
        cyclic_inputs = tuple((values[key], input_details[key])
                              for key in ('lateral_cyclic_mast_rad', 'longitudinal_cyclic_mast_rad'))
        prerequisites = {
            'Q6': (*scale_inputs, (lift_slope, input_details['lift_slope_per_rad'])),
            'λ': ((lambda_zero, axial_input), (induced, induced_input)),
            'μ': ((mu, advance_input),), 'p-hat': ((p_hat, rate_p_input),), 'q-hat': ((q_hat, rate_q_input),),
            'tan(δ3)': ((delta3_tan, coupling_input),), 'A-bar1': cyclic_inputs, 'B-bar1': cyclic_inputs,
        }
        for term, key in zip(('CS0', 'CS1', 'CS2', 'CC1', 'CC2', 'operating coning', 'a-bar1', 'b-bar1',
                              'inflow distribution K', 'Cdf'),
                             ('cs0', 'cs1', 'cs2', 'cc1', 'cc2', 'coning_rad', 'longitudinal_flap_rad',
                              'lateral_flap_rad', 'inflow_distribution', 'profile_drag_factor')):
            prerequisites[term] = ((values[key], input_details[key]),)
        first_wind_mast_blockers = (tuple(label for value, label in prerequisites.get(first_term, ()) if value is None)
                                    or (input_detail(f'finite {first_term}', 'N' if first_term == 'Q6' else 'dimensionless',
                                                     'pp. A-21, A-30–A-31'),))
    if not missing_wind_mast and not disabled_reason:
        induced_skew = distribution * induced
        cyclic_inflow = (cc1 * inflow + cs0 * inflow * inflow) / 2
        cyclic_coning = (cc2 + cs1 * inflow) * coning / 2
        profile_drag = drag * math.hypot(1, 4 * inflow / 3)
        if h_coefficient is not None or not coefficient_needed:
            # A-30 Section 9 uses C1R/L for the term proportional to total inflow.
            h_inflow_term = h_coefficient * inflow * flap_rate_term if coefficient_needed else 0.0
            h_bar = rotor_input_number(q6 * (
                cs0 * mu * inflow / 2 + cs2 * (flap_a - p_hat / 2)
                - h_inflow_term
                - cc2 * coning / 2 * (flap_b - 4 * induced_skew / 3 + q_hat)
                - cyclic_b * cyclic_inflow + cyclic_a * cyclic_coning
                - delta3_tan * (cc2 * coning * flap_a / 2 - cc1 * inflow * flap_b / 2
                                - 8 * cs2 * inflow * inflow * flap_b / 9)
                + profile_drag * (4 * mu / 3 - coning * q_hat)))
            if h_bar is None:
                missing.append('finite wind-mast H-bar')
        # A-31 Section 9, continued. Values already use each rotor's local signs.
        y_bar = rotor_input_number(q6 * (
            cs0 * mu * mu * flap_b / 2 + cs2 * (flap_b - 2 * induced_skew / 3 + q_hat / 2)
            - cc1 * inflow * (1.5 * (flap_b - 8 * induced_skew / 9) + q_hat)
            + cc2 * coning / 2 * (flap_a - p_hat) - 1.5 * cs1 * mu * coning
            + cyclic_b * cyclic_coning + cyclic_a * cyclic_inflow
            - delta3_tan * (cc2 * coning * flap_b / 2 + cc1 * inflow * flap_a / 2
                            + 8 * cs2 * inflow * inflow * flap_a / 9)
            + profile_drag * coning * p_hat))
        if y_bar is None:
            missing.append('finite wind-mast Y-bar')
    # A-31 Section 10 uses the same rotation in both local rotor frames.
    # Represent exact cardinal azimuths without a floating-point sine/cosine residue.
    cos_xi = sin_xi = None
    if xi is not None:
        cos_xi = 0.0 if abs(xi) == math.pi / 2 else math.cos(xi)
        sin_xi = 0.0 if xi == 0 or abs(xi) == math.pi else math.sin(xi)

    def rotate(h_weight, y_weight):
        if disabled_reason == A31_HY_DISPLAY_REASON:
            return None, disabled_reason, (disabled_reason,)
        if xi is None:
            return None, 'Requires a defined wind azimuth ξ', (wind_azimuth_input,)
        terms = ((h_bar, h_weight, 'H-bar'), (y_bar, y_weight, 'Y-bar'))
        required = [label for value, weight, label in terms if weight != 0 and value is None]
        if required:
            # Both wind-mast equations have the same input gate. H-bar has one extra coefficient.
            blockers = first_wind_mast_blockers or tuple(
                H_BAR_BLOCKER if label == 'H-bar' and coefficient_needed and h_coefficient is None else disabled_reason
                or input_detail(f'finite wind-mast {label}', 'N', 'pp. A-30–A-31')
                for label in required)
            return None, 'Requires ' + ' and '.join(required), blockers
        value = rotor_input_number(sum(value * weight for value, weight, _ in terms if weight != 0))
        reason = 'Requires a finite rotated force' if value is None else ''
        return value, reason, (reason,) if reason else ()

    h, h_reason, h_blockers = rotate(cos_xi, sin_xi)
    y, y_reason, y_blockers = rotate(-sin_xi if sin_xi is not None else None, cos_xi)
    missing_wind_mast_reason = 'Missing or invalid: ' + ', '.join(missing_wind_mast) if missing_wind_mast else ''
    h_bar_reason = ' '.join(filter(None, (H_BAR_BLOCKER if coefficient_needed and h_coefficient is None else '',
                                          missing_wind_mast_reason)))
    record('rotor_h_bar_n', h_bar, h_equation, units='N', status=force_status,
           reason=disabled_reason or h_bar_reason or 'Requires finite H-bar')
    record('rotor_y_bar_n', y_bar, 'NASA CR-166536 p. A-31, Section 9', units='N', status=force_status,
           reason=disabled_reason or missing_wind_mast_reason or 'Requires finite Y-bar')
    record('nasa_rotor_h_n', h, MAST_FORCE_ROTATION_SOURCE, units='N', status=force_status, reason=h_reason)
    record('nasa_rotor_y_n', y, MAST_FORCE_ROTATION_SOURCE, units='N', status=force_status, reason=y_reason)
    audit['nasa_rotor_h_first_blockers'] = ' | '.join(h_blockers)
    audit['nasa_rotor_y_first_blockers'] = ' | '.join(y_blockers)
    audit['nasa_in_plane_missing_inputs'] = (disabled_reason if disabled_reason == A31_HY_DISPLAY_REASON
                                             else ' | '.join(dict.fromkeys(filter(None, (*missing, disabled_reason)))))
    return h, y, audit


def xv15_profile_power_factor(profile_drag_factor, total_inflow, mu, coning_term=0.0):
    """Profile term in CR-166536 p. A-32, per Q6 times effective tip speed."""
    return (profile_drag_factor * math.hypot(1, (4 / 3) * total_inflow)
            * (.75 + (2 / 3) * mu * mu - coning_term))


def calculate_xv15_shaft_power(*, shaft_omega_rad_s, effective_tip_speed_mps, q6_n, mu,
                               total_inflow, induced_inflow, inflow_distribution, cs2, cc1, cc3,
                               lateral_cyclic_rad, longitudinal_cyclic_rad,
                               longitudinal_flap_rad, lateral_flap_rad, p_hat, q_hat,
                               profile_drag_factor, coning_rad=None, delta3_tan=None):
    """Evaluate the provisional CR-166536 A-32 model at a resolved rotor operating point.

    Angles and normalized rates use local wind-mast axes. Q6 times effective
    tip speed gives the aerodynamic power scale in watts. Shaft torque is
    positive for resistance to local rotation and uses unprimed shaft speed.
    """
    result = dict(status='UNAVAILABLE', reason='', lift_power_w=None, profile_power_w=None,
                  shaft_power_w=None, shaft_power_shp=None, shaft_torque_nm=None)
    positive_inputs = (('shaft speed Ω', shaft_omega_rad_s), ('effective tip speed Ω′R', effective_tip_speed_mps),
                       ('Q6', q6_n))
    inputs = (
        ('advance ratio μ', mu), ('total inflow λ', total_inflow), ('induced inflow λ_i', induced_inflow),
        ('inflow distribution K', inflow_distribution), ('CS2', cs2), ('CC1', cc1), ('CC3', cc3),
        ('wind-mast cyclic A-bar1', lateral_cyclic_rad), ('wind-mast cyclic B-bar1', longitudinal_cyclic_rad),
        ('wind-mast flap a-bar1', longitudinal_flap_rad), ('wind-mast flap b-bar1', lateral_flap_rad),
        ('wind-mast rate p-hat', p_hat), ('wind-mast rate q-hat', q_hat), ('profile drag Cdf', profile_drag_factor),
    )
    missing = [label for label, value in positive_inputs if rotor_input_number(value, positive=True) is None]
    missing.extend(label for label, value in inputs if rotor_input_number(value) is None)
    for label, value in (('advance ratio μ', mu), ('profile drag Cdf', profile_drag_factor)):
        if rotor_input_number(value) is not None and value < 0:
            missing.append(label)
    if rotor_input_number(q_hat) is not None and q_hat != 0 and mu != 0:
        if rotor_input_number(coning_rad) is None:
            missing.append('operating coning a0')
    has_rate_terms = any(rotor_input_number(rate) not in (None, 0) for rate in (p_hat, q_hat))
    if has_rate_terms and rotor_input_number(delta3_tan) is None:
        missing.append('pitch-flap coupling tan(δ3)')
    if missing:
        result['reason'] = 'Missing or invalid: ' + ', '.join(missing)
        return result

    # In A-32 the flap squares and their rate terms combine into two squares.
    # The cyclic and pitch-flap terms carry their own blade pitch coefficients.
    longitudinal_flap = longitudinal_flap_rad - p_hat
    lateral_flap = lateral_flap_rad - (4 / 3) * inflow_distribution * induced_inflow + q_hat
    cyclic_flap_factor = .5 * cc3 + cs2 * total_inflow
    pitch_flap_term = 0.0
    if has_rate_terms:
        pitch_flap_term = .5 * cc3 * delta3_tan * (lateral_flap_rad * p_hat + longitudinal_flap_rad * q_hat)
    lift_factor = (
        cs2 * (total_inflow - .5 * mu * p_hat)
        - cc1 * total_inflow * (total_inflow - mu * longitudinal_flap_rad)
        - .5 * cc3 * (longitudinal_flap * longitudinal_flap + lateral_flap * lateral_flap)
        - longitudinal_cyclic_rad * (cyclic_flap_factor * longitudinal_flap + .5 * cc1 * total_inflow * mu)
        + lateral_cyclic_rad * cyclic_flap_factor * lateral_flap
        - pitch_flap_term
    )
    coning_term = coning_rad * mu * q_hat if q_hat != 0 and mu != 0 else 0.0
    profile_factor = xv15_profile_power_factor(profile_drag_factor, total_inflow, mu, coning_term)
    power_scale = q6_n * effective_tip_speed_mps
    lift_power = power_scale * lift_factor
    profile_power = power_scale * profile_factor
    shaft_power = lift_power + profile_power
    torque = shaft_power / shaft_omega_rad_s
    if any(rotor_input_number(value) is None for value in (lift_power, profile_power, shaft_power, torque)):
        result['reason'] = 'The operating inputs yield nonfinite shaft power or torque.'
        return result
    result.update(status='PROVISIONAL', lift_power_w=lift_power, profile_power_w=profile_power,
                  shaft_power_w=shaft_power, shaft_power_shp=shaft_power / SHP_TO_W, shaft_torque_nm=torque)
    return result


def calculate_xv15_isolated_hover(ct, tip_mach):
    """Predict XV-15 metal-blade power at prescribed thrust in isolated hover.

    C_T uses shaft tip speed ΩR. With zero freestream in the axisymmetric
    model, total inflow equals induced inflow. The induced power term is
    T times induced speed, and the profile term uses CR-166536 A-22/A-32.
    All calculations are normalized by ρ A (ΩR)² for thrust and by
    ρ A (ΩR)³ for power. Neither blade pitch nor atmospheric density is
    required by this thrust-conditioned model.
    """
    result = dict(status='UNAVAILABLE', reason='', cp_predicted=None, cp_induced=None, cp_profile=None,
                  induced_inflow_ratio=None, inflow_iterations=None, inflow_status=None,
                  blade_drag_coefficient=None, solidity=None)
    ct, tip_mach = map(rotor_input_number, (ct, tip_mach))
    if ct is None or tip_mach is None:
        result['reason'] = 'Requires finite thrust coefficient and shaft tip Mach.'
        return result
    if not 0 < ct <= HOVER_CT_SUGGESTED_MAXIMUM:
        result.update(status='UNSUPPORTED', reason=(
            f'Isolated metal-blade hover requires positive C_T up to {HOVER_CT_SUGGESTED_MAXIMUM:g} '
            '(CR-177436 p. 53).'))
        return result
    if not 0 < tip_mach < 1:
        result.update(status='UNSUPPORTED', reason='Isolated hover requires a positive subsonic shaft tip Mach.')
        return result

    diameter_ft, blade_count, chord_ft, _, _ = XV15_GTRS_ROTOR_GEOMETRY
    solidity = rotor_solidity(blade_count, chord_ft, diameter_ft / 2)
    blade, _ = XV15_HY_BLADE['xv15_hy_blade_inputs']()
    # Fig. A1-3 uses thrust and DN only through T/DN. Divide both by DN,
    # then apply the isolated-hover limits for ground and paired-rotor effects.
    induced, iterations, status, reason = calculate_xv15_induced_inflow(
        thrust_n=ct, dn_n=1.0, mu=0.0, lambda_zero=0.0,
        tip_loss_factor=blade['tip_loss_factor'], ground_effect_factor=1.0, washout=None,
        side_by_side_factor=0.0, tandem_factor=0.0, report_equation=True,
    )
    result.update(induced_inflow_ratio=induced, inflow_iterations=iterations, inflow_status=status, solidity=solidity)
    if status != 'CONVERGED':
        result['reason'] = reason
        return result

    # A-20 reduces to the deck's a0 at zero advance ratio and mast angle.
    lift_slope = blade['blade_lift_a0']
    alpha_r = 7 * ct / (solidity * lift_slope)
    drag = xv15_blade_drag(*(blade[field] for field, _, _ in XV15_BLADE_DRAG_INPUTS), alpha_r, tip_mach)
    if drag is None or drag < 0:
        result['reason'] = 'The blade-drag equation did not return a finite nonnegative coefficient.'
        return result
    q6_over_dn = .5 * solidity * lift_slope
    cdf = drag / (blade_count * lift_slope)
    cp_induced = ct * induced
    cp_profile = q6_over_dn * xv15_profile_power_factor(cdf, induced, mu=0.0)
    result.update(status='CALCULATED', cp_predicted=cp_induced + cp_profile,
                  cp_induced=cp_induced, cp_profile=cp_profile, blade_drag_coefficient=drag)
    return result


def audit_rotor_value(audit, key, value, units, source, *, status='CALCULATED', reason=''):
    audit.update({key: value, f'{key}_units': units, f'{key}_source': source,
                  f'{key}_status': status if value is not None else 'UNAVAILABLE',
                  f'{key}_reason': reason})


def illustrative_rotor_status(status):
    return isinstance(status, str) and ('ASSUMED' in status or 'ILLUSTRATIVE' in status)


def resolve_xv15_induced_inflow(state, audit, *, thrust, mu, lambda_zero, reference_assumed=False,
                                report_equation=False, corrections=None, correction_reasons=None):
    equation = 'NASA CR-166536 Fig. A1-3, p. A-24, induced inflow for supplied thrust'
    source = state.source.strip() if isinstance(state.source, str) else ''
    missing = [label for value, label in ((thrust, 'T'), (audit['in_plane_dn_n'], 'DN'),
                                         (mu, 'μ'), (lambda_zero, 'λ₀')) if value is None]
    corrections, correction_reasons = corrections or {}, correction_reasons or {}
    factor_values = {}
    for key, symbol in (('tip_loss_factor', 'B'), ('ground_effect_factor', 'G'), ('washout', 'WASHOUT'),
                        ('side_by_side_factor', 'X_SS'), ('tandem_factor', 'X_SF')):
        value = rotor_input_number(getattr(state, key), positive=key == 'tip_loss_factor') if source else None
        factor_status, factor_source = in_plane_input_provenance(state, key)
        if value is None and key != 'tip_loss_factor':
            value = corrections.get(key)
            factor_status = ASSUMED_REFERENCE_CALCULATION if reference_assumed else 'CALCULATED'
            factor_source = 'NASA CR-166536 pp. 14, A-23, B-17, B-19–B-20 | CR-166537 p. 16'
        factor_values[key] = value
        if value is None and not (report_equation and key == 'washout' and factor_values['ground_effect_factor'] == 1):
            missing.append(symbol)
        audit_rotor_value(audit, f'in_plane_{key}', value, '1', f'{equation} | {factor_source}' if factor_source else equation,
                          status=factor_status, reason='' if value is not None else
                          correction_reasons.get(key) or f'UNRESOLVED: sourced {symbol} required')
    supplied = rotor_input_number(state.induced_inflow) if source else None
    if supplied is not None:
        input_status, input_source = in_plane_input_provenance(state, 'induced_inflow')
        status = (f'{ASSUMED_REFERENCE_INPUT} / NOT ITERATED' if input_status == ASSUMED_REFERENCE_INPUT
                  else 'PROVIDED / NOT ITERATED')
        reason = 'Assumed operating λ_i supplied' if input_status == ASSUMED_REFERENCE_INPUT else 'Sourced operating λ_i supplied'
        audit_rotor_value(audit, 'in_plane_induced_inflow', supplied, '1',
                          f'{equation} | {input_source}', status=status, reason=reason)
        audit_rotor_value(audit, 'in_plane_induced_iteration_count', None, '1', equation,
                          status='NOT ITERATED', reason=reason)
        audit['in_plane_induced_convergence_status'] = status
        audit['in_plane_induced_convergence_source'] = equation
        audit['in_plane_induced_convergence_reason'] = reason
        return

    if missing:
        reason = 'UNRESOLVED. Missing or invalid: ' + ', '.join(missing)
        audit_rotor_value(audit, 'in_plane_induced_inflow', None, '1', equation, reason=reason)
        audit_rotor_value(audit, 'in_plane_induced_iteration_count', None, '1', equation, reason=reason)
        audit['in_plane_induced_convergence_status'] = 'UNAVAILABLE'
        audit['in_plane_induced_convergence_source'] = equation
        audit['in_plane_induced_convergence_reason'] = reason
        return

    inflow, iterations, status, reason = calculate_xv15_induced_inflow(
        thrust_n=thrust, dn_n=audit.get('in_plane_dn_n'), mu=mu, lambda_zero=lambda_zero,
        report_equation=report_equation, **factor_values)
    if inflow is not None and reference_assumed:
        status += ' / ASSUMED REFERENCE INPUTS'
    audit_rotor_value(audit, 'in_plane_induced_inflow', inflow, '1', equation,
                      status=status, reason=reason)
    audit_rotor_value(audit, 'in_plane_induced_iteration_count', iterations, '1', equation,
                      status=status, reason=reason)
    audit['in_plane_induced_convergence_status'] = status
    audit['in_plane_induced_convergence_source'] = equation
    audit['in_plane_induced_convergence_reason'] = reason


def calculate_xv15_flapping_a_matrix(state, derived, *, radius, q6, mu, lambda_zero, delta3_tan):
    """Build the A-26 wind-mast stiffness matrix in N·m/rad."""
    theta, tw34, spring = map(rotor_input_number, (state.root_collective_rad, state.tw34_rad,
                                                    state.flapping_spring_nm_per_rad))
    coning = rotor_input_number(state.coning_rad)
    coning = derived.get('coning_rad') if coning is None else coning
    induced = derived.get('induced_inflow')
    distribution = rotor_input_number(state.inflow_distribution)
    distribution = derived.get('inflow_distribution') if distribution is None else distribution
    if not state.source or None in (radius, q6, mu, lambda_zero, delta3_tan, theta, tw34, spring,
                                   coning, induced, distribution):
        return None
    sin_pitch, cos_pitch = math.sin(theta - tw34), math.cos(theta - tw34)
    moment_scale = radius * q6
    inflow_term = (lambda_zero + induced) / 6 * sin_pitch
    skew_term = mu / 18 * (coning * mu + distribution * induced) * sin_pitch
    long_term = (1 / 8 + mu * mu / 18) * cos_pitch
    lat_term = (1 / 8 + mu * mu / 6) * cos_pitch
    return (
        moment_scale * delta3_tan * (inflow_term + long_term) + spring,
        moment_scale * (long_term + skew_term * delta3_tan),
        moment_scale * ((-1 / 8 + mu * mu / 18) * cos_pitch + skew_term * delta3_tan),
        moment_scale * delta3_tan * (inflow_term + lat_term) + spring,
    )


def resolve_xv15_flapping(state, derived, audit, *, force_status, xi=None, a_matrix=None):
    equation = 'NASA CR-166536 pp. A-22, A-26–A-28, C x_dot + A x = B in wind-mast axes'
    source = state.source.strip() if isinstance(state.source, str) else ''
    missing = []

    def supplied(key, value, units, *, positive=False, state_field=None):
        value = rotor_input_number(value, positive=positive) if source else None
        if value is None:
            missing.append(key)
        status, input_source = in_plane_input_provenance(state, state_field or key)
        audit_rotor_value(audit, f'in_plane_{key}', value, units,
                          f'{equation} | {input_source}' if input_source else equation,
                          status=status, reason='' if value is not None else f'UNRESOLVED: sourced {key} required')
        return value

    def terms(field, keys, units):
        raw = getattr(state, field)
        if not isinstance(raw, (tuple, list)) or len(raw) != len(keys):
            raw = (None,) * len(keys)
        return tuple(supplied(key, value, units, state_field=field) for key, value in zip(keys, raw))

    c11, c12, c21, c22 = terms('flapping_c_matrix', ('C11', 'C12', 'C21', 'C22'), 'N m s/rad')
    a_fields = ('A11', 'A12', 'A21', 'A22')
    if state.flapping_a_matrix is None and a_matrix is not None:
        a11, a12, a21, a22 = tuple(map(rotor_input_number, a_matrix))
        for field, value in zip(a_fields, (a11, a12, a21, a22)):
            audit_rotor_value(audit, f'in_plane_{field}', value, 'N m/rad', 'NASA CR-166536 p. A-26',
                              status=force_status, reason='' if value is not None else 'Nonfinite calculated coefficient')
            if value is None:
                missing.append(field)
    else:
        a11, a12, a21, a22 = terms('flapping_a_matrix', a_fields, 'N m/rad')
    b1, b2 = terms('flapping_forcing_nm', ('B1_with_controls', 'B2_with_controls'), 'N m')
    prior_a, prior_b = terms('flapping_prior_rad', ('prior_a_bar1', 'prior_b_bar1'), 'rad')
    step = supplied('flapping_step_s', state.flapping_step_s, 's', positive=True)
    current_a = rotor_input_number(state.longitudinal_flap_rad) if source else None
    current_b = rotor_input_number(state.lateral_flap_rad) if source else None
    result_a = result_b = None
    rate_a = rate_b = None
    matrix_det = None
    if None not in (c11, c12, c21, c22):
        matrix_det = rotor_input_number(c11 * c22 - c12 * c21)
    rate_state = (current_a, current_b) if None not in (current_a, current_b) else (prior_a, prior_b)
    if matrix_det and None not in (a11, a12, a21, a22, b1, b2, *rate_state):
        # A-28 uses det(C) to solve C x_dot = B - A x.
        a, b = rate_state
        forcing_a = b1 - a11 * a - a12 * b
        forcing_b = b2 - a21 * a - a22 * b
        rate_a = rotor_input_number((c22 * forcing_a - c12 * forcing_b) / matrix_det)
        rate_b = rotor_input_number((c11 * forcing_b - c21 * forcing_a) / matrix_det)
    reason = 'UNRESOLVED: ' + ', '.join(missing) if missing else ''
    if current_a is not None or current_b is not None:
        reason = ('Sourced current flapping states supplied' if None not in (current_a, current_b) else
                  'Supply both current flapping states, or omit them and provide a complete matrix step')
    elif not missing:
        # Backward Euler with the supplied, fixed step matrices. A-28 requires nonsingular C.
        m11, m12 = c11 + step * a11, c12 + step * a12
        m21, m22 = c21 + step * a21, c22 + step * a22
        step_det = rotor_input_number(m11 * m22 - m12 * m21)
        if matrix_det and step_det:
            rhs1 = c11 * prior_a + c12 * prior_b + step * b1
            rhs2 = c21 * prior_a + c22 * prior_b + step * b2
            result_a = rotor_input_number((rhs1 * m22 - m12 * rhs2) / step_det)
            result_b = rotor_input_number((m11 * rhs2 - rhs1 * m21) / step_det)
        if None in (result_a, result_b):
            result_a = result_b = None
            reason = 'Finite, nonsingular C and C + dt A and finite updated states required'
        else:
            derived.update(longitudinal_flap_rad=result_a, lateral_flap_rad=result_b)
    for key, value in (('a_bar1', result_a), ('b_bar1', result_b)):
        audit_rotor_value(audit, f'in_plane_integrated_{key}_rad', value, 'rad', equation + ' | backward Euler',
                          status=force_status, reason=reason)
    for key, value in (('a_bar1', rate_a), ('b_bar1', rate_b)):
        audit_rotor_value(audit, f'in_plane_{key}_rate_rad_s', value, 'rad/s', equation, status=force_status,
                          reason='' if value is not None else 'UNRESOLVED: requires C, A, B and a wind-mast flap state')

    flap_a, flap_b = (result_a, result_b) if result_a is not None else (current_a, current_b)
    a_mast = b_mast = None
    if None not in (xi, flap_a, flap_b):
        cos_xi, sin_xi = math.cos(xi), math.sin(xi)
        a_mast = flap_a * cos_xi + flap_b * sin_xi
        b_mast = -flap_a * sin_xi + flap_b * cos_xi
    for key, value in (('a1', a_mast), ('b1', b_mast)):
        audit_rotor_value(audit, f'in_plane_mast_{key}_rad', value, 'rad',
                          'NASA CR-166536 p. A-29, Section 8', status=force_status,
                          reason='' if value is not None else 'UNRESOLVED: requires wind azimuth and both wind-mast flap angles')


def xv15_mast_axes_body(sign, sin_beta, cos_beta, sin_phi, cos_phi):
    """CR-166536 A-18/A-19 local mast axes expressed in body coordinates."""
    return (
        (cos_beta, -sign * sin_beta * sin_phi, sin_beta * cos_phi),
        (0.0, sign * cos_phi, sin_phi),
        (-sin_beta, -sign * cos_beta * sin_phi, cos_beta * cos_phi),
    )


def calculate_xv15_rotor_flow(inputs, aircraft, beta_deg, pitch_deg, forward_mps, up_mps, air_density,
                             *, rotor_mast_angles_deg=None, mast_angle_source=None, temperature_c=None,
                             cg_airspeed_mps=None, in_plane_mode=None, allow_illustrative_hy=False):
    """Apply CR-166536 hub, wind-mast and force-coefficient equations per rotor."""
    def sum_products(*terms):
        # A known zero multiplier removes the other input's dependency.
        active_terms = [(left, right) for left, right in terms if left != 0 and right != 0]
        if any(None in term for term in active_terms):
            return None
        return rotor_input_number(sum(left * right for left, right in active_terms))

    def project_load(terms, missing):
        active_terms = [term for term in terms if term[0] != 0]
        missing = list(missing)
        for _, value, label, value_source, _ in active_terms:
            if value is None:
                missing.append(label)
            elif not value_source:
                missing.append(f'source for {label}')
        if missing:
            return None, 'UNAVAILABLE', 'Missing or invalid: ' + ', '.join(missing)
        value = rotor_input_number(sum(weight * force for weight, force, *_ in active_terms))
        if value is None:
            return None, 'UNAVAILABLE', 'Requires a finite result'
        statuses = [term[4] for term in active_terms]
        if any(status in (ASSUMED_REFERENCE_INPUT, ASSUMED_REFERENCE_CALCULATION) for status in statuses):
            status = ASSUMED_REFERENCE_CALCULATION
        else:
            status = ILLUSTRATIVE_CALCULATION if any(map(illustrative_rotor_status, statuses)) else 'CALCULATED'
        return value, status, ''

    source = inputs.source.strip() if isinstance(inputs.source, str) else ''
    calculated_status = 'CALCULATED'
    u, v, w = map(rotor_input_number, inputs.body_velocity_mps)
    reported_u, reported_w = u, w
    if inputs.planar_kinematics and None not in (pitch_deg, forward_mps, up_mps):
        # The horizontal component is already projected onto aircraft heading.
        # This is the pitch rotation of (forward, 0, -up) into body axes.
        pitch = math.radians(pitch_deg)
        if u is None:
            u = forward_mps * math.cos(pitch) + up_mps * math.sin(pitch)
        if w is None:
            w = forward_mps * math.sin(pitch) - up_mps * math.cos(pitch)
    body_known = None not in (u, v, w)
    body_status = 'UNAVAILABLE' if (u, v, w) == (None, None, None) else 'PARTIAL'
    if body_known:
        body_status = 'CALCULATED / ASSUMED' if inputs.planar_kinematics else 'PROVIDED'
    cg_airspeed = rotor_input_number(math.hypot(u, v, w)) if body_known else None
    airspeed_source = 'NASA CR-166536 p. A-7, V_T = magnitude of CG air-relative velocity'
    if cg_airspeed is None:
        cg_airspeed = rotor_input_number(cg_airspeed_mps)
        if cg_airspeed is not None and cg_airspeed >= 0:
            airspeed_source += ' | Phase 2 inertial air-relative velocity'
        else:
            cg_airspeed = None
    if cg_airspeed is None and inputs.planar_kinematics and None not in (forward_mps, up_mps):
        cg_airspeed = rotor_input_number(math.hypot(forward_mps, up_mps))
        airspeed_source += ' | Phase 2 planar air-relative velocity'
    sound_speed = speed_of_sound_mps(temperature_c)
    p, q, r = map(rotor_input_number, inputs.body_rates_rad_s)
    rates_known = None not in (p, q, r)
    fixed_rates = inputs.body_rate_mode == 'fixed'
    prescribed_rates = inputs.body_rate_mode == 'prescribed'
    rates_status = ('USER-PRESCRIBED' if prescribed_rates else
                    'ASSUMED' if fixed_rates or inputs.planar_kinematics else 'PROVIDED')
    rates_source = inputs.body_rates_source or (ZERO_RATES_SOURCE if rates_status == 'ASSUMED' else source)
    beta_deg = rotor_input_number(beta_deg)
    if beta_deg is not None and not 0 <= beta_deg <= 90:
        beta_deg = None
    if rotor_mast_angles_deg is None:
        rotor_mast_angles_deg = (beta_deg, beta_deg)
    rotor_mast_angles_deg = tuple(angle if angle is not None and 0 <= angle <= 90 else None
                                  for angle in map(rotor_input_number, rotor_mast_angles_deg))
    phi_deg = rotor_input_number(inputs.lateral_mast_tilt_deg)
    if phi_deg is not None:
        phi = math.radians(phi_deg)
        sin_phi, cos_phi = math.sin(phi), math.cos(phi)
        if abs(phi_deg) == 90:
            cos_phi = 0.0
    lever_terms = (None, None, None)
    geometry_status = 'PROVIDED'
    if rotor_mast_angles_deg[0] == rotor_mast_angles_deg[1]:
        lever_terms = tuple(map(rotor_input_number, inputs.hub_offsets_m))
        common_mast_angle = rotor_mast_angles_deg[0]
        if None not in (phi_deg, common_mast_angle) and inputs.hub_geometry is not None:
            lever_terms = inputs.hub_geometry.lever_terms_m(math.radians(common_mast_angle), phi)
            geometry_status = calculated_status

    def resolve_hub_arm(sign, mast_angle, signed_offset, arm_source):
        status = geometry_status
        if signed_offset is not None:
            offset = (tuple(map(rotor_input_number, signed_offset))
                      if isinstance(signed_offset, (tuple, list)) and len(signed_offset) == 3 else (None,) * 3)
            status = 'ILLUSTRATIVE / UNVERIFIED' if inputs.illustrative_hub_offsets else 'PROVIDED'
        else:
            lx, ly, lz = lever_terms
            if status == 'PROVIDED' and None not in (mast_angle, phi_deg) and inputs.hub_geometry is not None:
                lx, ly, lz = inputs.hub_geometry.lever_terms_m(math.radians(mast_angle), phi)
                status = calculated_status
            offset = (lx, None if ly is None else sign * ly, None if lz is None else -lz)
        arm_source = (arm_source.strip() if isinstance(arm_source, str) else '') or source
        return offset, status if None not in offset and arm_source else 'UNAVAILABLE', arm_source

    sides = ('left', 'right')
    hub_arms = tuple(
        resolve_hub_arm(sign, mast_angle, offset, arm_source)
        for sign, mast_angle, offset, arm_source in zip(
            (-1, 1), rotor_mast_angles_deg,
            (inputs.left_hub_offset_body_m, inputs.right_hub_offset_body_m),
            (inputs.left_hub_offset_source, inputs.right_hub_offset_source)))
    geometry_known = all(status != 'UNAVAILABLE' for _, status, _ in hub_arms)
    geometry_blocker = ''
    if prescribed_rates and not geometry_known:
        gaps = []
        for side, (offset, _, arm_source) in zip(sides, hub_arms):
            axes = ', '.join(axis for axis, value in zip('xyz', offset) if value is None)
            if axes:
                gaps.append(f'{side} {axes}')
            elif not arm_source:
                gaps.append(f'{side} offset source')
        geometry_blocker = ('Prescribed body-rate airflow requires sourced, signed CG-to-hub x/y/z offsets '
                            f'in body axes for both rotors (m). Missing or invalid: {"; ".join(gaps)}. '
                            'The bundled XML conversion-axis coordinates and candidate CG are unverified for this use.')
    diameter = rotor_input_number(aircraft.rotor_diameter_ft, positive=True)
    radius = diameter * 0.3048 / 2 if diameter is not None else None
    blades = rotor_input_number(getattr(aircraft, 'rotor_blades_per_hub', None), positive=True)
    chord_ft = rotor_input_number(getattr(aircraft, 'blade_chord_ft', None), positive=True)
    chord_m = chord_ft * 0.3048 if chord_ft is not None else None
    solidity = rotor_solidity(blades, chord_m, radius)
    delta3_deg = rotor_input_number(getattr(aircraft, 'rotor_delta3_deg', None))
    delta3_tan = math.tan(math.radians(delta3_deg)) if delta3_deg is not None else None
    precone_deg = rotor_input_number(getattr(aircraft, 'rotor_precone_deg', None))
    precone_rad = math.radians(precone_deg) if precone_deg is not None else None
    precone_source = f'rotor.xml: {ROTOR_PRECONE_XML_PATH} (deg × π/180)'
    density = rotor_input_number(air_density, positive=True)
    zero_body_rates = (p, q, r) == (0, 0, 0)
    lxh, lyh, lzh = lever_terms
    audit = dict(body_u_mps=u, body_v_mps=v, body_w_mps=w, body_velocity_status=body_status,
                 body_p_rad_s=p, body_q_rad_s=q, body_r_rad_s=r,
                 body_rates_status=rates_status if rates_known else 'UNAVAILABLE',
                 body_rate_geometry_blocker=geometry_blocker,
                 lateral_mast_tilt_deg=phi_deg, lxh_m=lxh, lyh_m=lyh, lzh_m=lzh,
                 lateral_mast_tilt_status='PROVIDED' if phi_deg is not None else 'UNAVAILABLE',
                 lateral_mast_tilt_source=inputs.lateral_mast_tilt_source or source,
                 hub_geometry_xml_fields_inspected=HUB_XML_INSPECTED,
                 rotor_radius_m=radius, rotor_radius_status=calculated_status if radius is not None else 'UNAVAILABLE',
                 rotor_geometry_source=f'rotor.xml: {ROTOR_DIAMETER_XML_PATH} (ft × 0.3048 / 2)',
                 rotor_blade_count=blades, rotor_blade_count_status='XML-SOURCED' if blades is not None else 'UNAVAILABLE',
                 rotor_blade_count_source='rotor.xml: proprotor_and_drive_system/rotor_blades_per_hub',
                 rotor_blade_chord_m=chord_m, rotor_blade_chord_status='CALCULATED' if chord_m is not None else 'UNAVAILABLE',
                 rotor_blade_chord_source='rotor.xml: proprotor_and_drive_system/blade_chord (in × 0.0254)',
                 rotor_solidity=solidity, rotor_solidity_status='CALCULATED' if solidity is not None else 'UNAVAILABLE',
                 rotor_solidity_source='NASA CR-166536 p. A-16, blade count × chord / (pi × radius)',
                 rotor_delta3_deg=delta3_deg, rotor_delta3_status='XML-SOURCED' if delta3_deg is not None else 'UNAVAILABLE',
                 rotor_delta3_source=f'rotor.xml: {ROTOR_DELTA3_XML_PATH}',
                 rotor_delta3_tan=delta3_tan, rotor_delta3_tan_status='CALCULATED' if delta3_tan is not None else 'UNAVAILABLE',
                 rotor_delta3_tan_source='NASA CR-166536 p. A-16, tan(radians(delta3 from rotor.xml))',
                 rotor_cg_airspeed_mps=cg_airspeed,
                 rotor_cg_airspeed_status=calculated_status if cg_airspeed is not None else 'UNAVAILABLE',
                 rotor_cg_airspeed_source=airspeed_source,
                 rotor_cg_airspeed_reason='' if cg_airspeed is not None else 'CG air-relative velocity required',
                 air_speed_of_sound_mps=sound_speed,
                 air_speed_of_sound_status=calculated_status if sound_speed is not None else 'UNAVAILABLE',
                 air_speed_of_sound_source=SOUND_SPEED_SOURCE + ' | environment °C + 273.15, dry-air γ = 1.4 and R = 287.05 J/(kg K)',
                 air_speed_of_sound_reason='' if sound_speed is not None else 'Air temperature above absolute zero required',
                 air_density_status='USER-PRESCRIBED' if density is not None else 'UNAVAILABLE',
                 air_density_source='TMPE environment air-density input held constant',
                 rotor_flow_source=source, rotor_flow_assumptions=inputs.assumptions)
    projection_source = 'Heading-aligned Phase 2 air-relative velocity and prescribed pitch'
    for name, value, status, value_source in (
        ('u', u, 'PROVIDED' if reported_u is not None else calculated_status,
         source if reported_u is not None else projection_source),
        ('v', v, 'ASSUMED' if inputs.planar_kinematics else 'PROVIDED',
         PLANAR_V_SOURCE if inputs.planar_kinematics else source),
        ('w', w, 'PROVIDED' if reported_w is not None else calculated_status,
         source if reported_w is not None else projection_source),
        ('p', p, rates_status, rates_source),
        ('q', q, rates_status, rates_source),
        ('r', r, rates_status, rates_source),
    ):
        audit[f'body_{name}_status'] = status if value is not None else 'UNAVAILABLE'
        audit[f'body_{name}_source'] = value_source
    missing = [label for value, label in (
        (u, 'body-axis U for mast-plane hub velocity and μ'),
        (v, 'body-axis V for mast-plane hub velocity and μ'),
        (w, 'body-axis W for mast-plane hub velocity and μ'),
        (p, 'body roll rate p for hub velocity and Ω′'),
        (q, 'body pitch rate q for hub velocity and Ω′'),
        (r, 'body yaw rate r for hub velocity and Ω′'),
        (phi_deg, 'lateral mast tilt phi_m for μ'),
        (radius, 'positive rotor radius R for μ and C_RF'),
        (density, 'positive air density rho for C_RF'),
    ) if value is None]
    if not source:
        missing.append('source for the rotor operating inputs')

    selected_force_assumptions = [inputs.assumptions] if inputs.assumptions else []
    wind_mast_assumptions = inputs.assumptions
    if fixed_rates:
        wind_mast_assumptions += ' Fixed-attitude assumption sets p = q = r = 0 rad/s.'
    elif prescribed_rates:
        wind_mast_assumptions += ' ' + PRESCRIBED_RATES_ASSUMPTION
    if geometry_blocker:
        missing.append(geometry_blocker)

    def body_hub_velocity(offset):
        if geometry_blocker or (prescribed_rates and not rates_known):
            return (None, None, None)
        x, y, z = offset
        return (
            sum_products((1, u), (q, z), (r, -y if y is not None else None)),
            sum_products((1, v), (r, x), (p, -z if z is not None else None)),
            sum_products((1, w), (p, y), (q, -x if x is not None else None)),
        )

    hub_body_velocities = tuple(body_hub_velocity(arm[0]) for arm in hub_arms)
    beta_f = math.atan2(v, math.hypot(u, w)) if body_known and (u or v or w) else None
    illustrative_mode = in_plane_mode == 'illustrative' or allow_illustrative_hy
    report_equation = in_plane_mode in ('equation', 'illustrative')
    correction_values, correction_reasons = {}, {}
    if report_equation:
        right_rpm = rotor_input_number(inputs.right.rpm, positive=True)
        hub_heights = {side: getattr(getattr(inputs, side).in_plane_state, 'hub_height_agl_m', None) for side in sides}
        correction_values, correction_reasons = XV15_HY_INFLOW['calculate_xv15_inflow_corrections'](
            radius_m=radius, hub_height_m=hub_heights, body_u_mps=u, body_v_mps=v,
            left_hub_body_mps=hub_body_velocities[0], right_hub_body_mps=hub_body_velocities[1],
            right_omega_rad_s=right_rpm * math.tau / 60 if right_rpm is not None else None)

    for side, sign, operating_point, mast_angle_deg, (offset, offset_status, arm_source), (u_hb, v_hb, w_hb) in zip(
            sides, (-1, 1), (inputs.left, inputs.right), rotor_mast_angles_deg, hub_arms, hub_body_velocities):
        axes_known = None not in (mast_angle_deg, phi_deg)
        if mast_angle_deg is not None:
            beta = math.radians(mast_angle_deg)
            sin_beta = math.sin(beta)
            cos_beta = 0.0 if mast_angle_deg == 90 else math.cos(beta)
        x, y_offset, z = offset
        if not prescribed_rates and not zero_body_rates:
            missing.extend(f'{side} CG-to-hub body {axis} for rate correction'
                           for axis, value in zip('xyz', offset) if value is None)
        rpm = rotor_input_number(operating_point.rpm, positive=True)
        speed_status = (ASSUMED_REFERENCE_CALCULATION if operating_point.rpm_status == ASSUMED_REFERENCE_INPUT
                        else calculated_status)
        t, h, y = map(rotor_input_number, (operating_point.t_n, operating_point.h_n, operating_point.y_n))
        if in_plane_mode is not None:
            h = y = None
        missing.extend(f'{side} {label}' for value, label in (
            (mast_angle_deg, 'mast angle beta_m for mast-axis hub velocity and μ'),
            (rpm, 'operating rotor RPM for Ω, μ and C_RF'),
            (t, 'mast-axis T (axial thrust) for C_RF'),
        ) if value is None)
        omega = rpm * (math.tau / 60) if rpm is not None else None
        omega_effective = hub_u = hub_v = hub_w = advance_ratio = force_coefficient = None
        xi = mast_plane_speed = lambda_zero = p_hat = q_hat = tip_speed = None
        if zero_body_rates:
            omega_effective = omega
        elif axes_known:
            # A-16 rotor angular velocity in space. The two sides counter-rotate.
            omega_effective = rotor_input_number(sum_products(
                (1, omega), (sign * sin_beta * cos_phi, p),
                (cos_beta * sin_phi, q), (-sign * cos_beta * cos_phi, r),
            ), positive=True)
        if omega_effective is None:
            missing.append(f'{side} positive effective rotor speed Omega prime')
        if None not in (omega_effective, radius):
            tip_speed = rotor_input_number(omega_effective * radius, positive=True)
        shaft_tip_speed = rotor_input_number(omega * radius, positive=True) if None not in (omega, radius) else None
        shaft_tip_mach = (rotor_input_number(shaft_tip_speed / sound_speed)
                          if None not in (shaft_tip_speed, sound_speed) else None)
        tip_mach_inputs = (
            (cg_airspeed, 'CG airspeed V_T'), (tip_speed, 'effective speed Ω′ and radius'),
            (mast_angle_deg, 'mast angle β_m'), (sound_speed, 'speed of sound'),
        )
        tip_mach_missing = [label for value, label in tip_mach_inputs if value is None]
        tip_mach = None
        if not tip_mach_missing:
            # A-21 uses effective Ω′ and CG speed. The norm is the law-of-cosines expression.
            tip_mach = rotor_input_number(math.hypot(cg_airspeed + tip_speed * cos_beta,
                                                     tip_speed * sin_beta) / sound_speed)
        axes = xv15_mast_axes_body(sign, sin_beta, cos_beta, sin_phi, cos_phi) if axes_known else None

        def to_mast(ub, vb, wb):
            if not axes_known:
                vm = sum_products((sign * cos_phi, vb), (sin_phi, wb)) if phi_deg is not None else None
                return None, vm, None
            return tuple(sum_products(*zip(axis, (ub, vb, wb))) for axis in axes)

        hub_u, hub_v, hub_w = to_mast(u_hb, v_hb, w_hb)
        hub_velocity_calculated_status = (ILLUSTRATIVE_CALCULATION if inputs.illustrative_hub_offsets else calculated_status)
        hub_body_source = 'NASA CR-166536 pp. A-18–A-19, V_hub = V_cg + body_rates × offset'
        hub_mast_source = 'NASA CR-166536 pp. A-18–A-19, local ' + side + ' mast transform'
        if fixed_rates or prescribed_rates:
            hub_body_source += ' | ' + rates_source
            hub_mast_source += ' | ' + rates_source
        if prescribed_rates and offset_status != 'UNAVAILABLE':
            hub_body_source += ' | ' + arm_source
            hub_mast_source += ' | ' + arm_source
        hub_body_reason = '' if None not in (u_hb, v_hb, w_hb) else geometry_blocker or (
            'Requires finite CG air-relative velocity and applicable body rates and CG-to-hub offset')
        hub_mast_reason = '' if None not in (hub_u, hub_v, hub_w) else geometry_blocker or (
            'Requires finite hub velocity in body axes and applicable mast angles')
        # The translational contribution is independently known without CG arms
        # or rate history. Its shaft-normalized ratios are reference quantities.
        cg_um, cg_vm, cg_wm = to_mast(u, v, w)
        cg_in_plane = None if None in (cg_um, cg_vm) else math.hypot(cg_um, cg_vm)
        cg_flow_source = 'CG external air-relative velocity projected with CR-166536 pp. A-18–A-19 mast axes'
        for name, value, unit in (
            ('u_mast_mps', cg_um, 'm/s'), ('v_mast_mps', cg_vm, 'm/s'), ('w_mast_mps', cg_wm, 'm/s'),
            ('mu_shaft', None if None in (cg_in_plane, shaft_tip_speed) else cg_in_plane / shaft_tip_speed, '1'),
            ('lambda_zero_shaft', None if None in (cg_wm, shaft_tip_speed) else -cg_wm / shaft_tip_speed, '1'),
            ('xi_rad', math.atan2(cg_vm, cg_um) if cg_in_plane is not None and cg_in_plane > 0 else None, 'rad'),
        ):
            reason = 'Undefined at zero mast-plane speed' if name == 'xi_rad' and cg_in_plane == 0 else (
                'Requires the applicable CG external velocity, mast angles and shaft tip speed for normalized ratios')
            audit_rotor_value(audit, f'{side}_cg_external_{name}', rotor_input_number(value), unit,
                              cg_flow_source, reason='' if value is not None else reason)
        if None not in (hub_u, hub_v):
            mast_plane_speed = rotor_input_number(math.hypot(hub_u, hub_v))
            if mast_plane_speed is not None:
                if mast_plane_speed > 0:
                    xi = math.atan2(hub_v, hub_u)
                if tip_speed is not None:
                    advance_ratio = rotor_input_number(mast_plane_speed / tip_speed)
        if tip_speed is not None:
            if hub_w is not None:
                lambda_zero = rotor_input_number(-hub_w / tip_speed)
            if advance_ratio is None:
                missing.append(f'{side} finite mast-plane advance ratio')
        if None not in (xi, omega_effective) and axes_known:
            # A-16/A-17: the left rotor signs are applied before the local azimuth rotation.
            p_mast = sum_products((sign * cos_beta, p), (-sin_beta * sin_phi, q),
                                  (sign * sin_beta * cos_phi, r))
            q_mast = sum_products((cos_phi, q), (sign * sin_phi, r))
            cos_xi, sin_xi = math.cos(xi), math.sin(xi)
            cos_xi = 0.0 if abs(xi) == math.pi / 2 else cos_xi
            sin_xi = 0.0 if abs(xi) == math.pi else sin_xi
            p_hat = sum_products((cos_xi / omega_effective, p_mast), (sin_xi / omega_effective, q_mast))
            q_hat = sum_products((-sin_xi / omega_effective, p_mast), (cos_xi / omega_effective, q_mast))
        state = operating_point.in_plane_state or XV15InPlaneState()
        assumed_thrust = t is not None and illustrative_rotor_status(operating_point.t_status)
        reference_assumed = operating_point.reference_assumed or bool(state.reference_assumed_fields)
        calculated_force_status = (ASSUMED_REFERENCE_CALCULATION if reference_assumed else ILLUSTRATIVE_CALCULATION
                                   if illustrative_mode or assumed_thrust or state.assumptions
                                   or inputs.illustrative_hub_offsets else 'CALCULATED')
        derived, derivation_audit = calculate_xv15_blade_performance(
            state, mu=advance_ratio, tip_mach=tip_mach, mast_angle_deg=mast_angle_deg, density=density,
            radius=radius, tip_speed=tip_speed, solidity=solidity, blade_count=blades, thrust_n=t,
            omega_effective=omega_effective, precone_rad=precone_rad, precone_source=precone_source,
            reference_assumed=reference_assumed)
        for key in ('in_plane_cr166536_ct', 'in_plane_cr166536_ct_over_sigma', 'in_plane_blade_alpha_r_rad', 'in_plane_blade_cd',
                    'in_plane_derived_cdf', 'in_plane_derived_coning_rad'):
            if derivation_audit[key] is not None:
                derivation_audit[f'{key}_status'] = calculated_force_status
        if state.assumptions and not reference_assumed:
            for key in ('in_plane_derived_lift_slope_per_rad', 'in_plane_q6_n'):
                if derivation_audit[key] is not None:
                    derivation_audit[f'{key}_status'] = ILLUSTRATIVE_CALCULATION
        resolve_xv15_induced_inflow(state, derivation_audit, thrust=t, mu=advance_ratio, lambda_zero=lambda_zero,
                                    reference_assumed=reference_assumed, report_equation=report_equation,
                                    corrections=correction_values.get(side), correction_reasons=correction_reasons.get(side))
        induced = derivation_audit.get('in_plane_induced_inflow')
        if induced is not None:
            derived['induced_inflow'] = induced
            if assumed_thrust and not reference_assumed and state.induced_inflow is None:
                for key in ('in_plane_induced_inflow_status', 'in_plane_induced_convergence_status'):
                    derivation_audit[key] += ' / ' + ILLUSTRATIVE_ROTOR_FLOW
        if state.inflow_distribution is None or not state.source:
            distribution, reason = XV15_HY_INFLOW['calculate_xv15_inflow_distribution'](
                advance_ratio, beta_f, coefficients=state.inflow_distribution_coefficients if state.source else None)
            if distribution is not None:
                derived['inflow_distribution'] = distribution
            provenance = (' | ' + state.reference_input_source
                          if 'inflow_distribution_coefficients' in state.reference_assumed_fields else '')
            audit_rotor_value(derivation_audit, 'in_plane_inflow_distribution', distribution, '1',
                              'NASA CR-166536 p. A-29, Section 7, and p. B-18' + provenance,
                              status=calculated_force_status, reason=reason)
        a_matrix = calculate_xv15_flapping_a_matrix(
            state, derived, radius=radius, q6=derivation_audit.get('in_plane_q6_n'),
            mu=advance_ratio, lambda_zero=lambda_zero, delta3_tan=delta3_tan)
        resolve_xv15_flapping(state, derived, derivation_audit, force_status=calculated_force_status, xi=xi,
                              a_matrix=a_matrix)
        equation_blocker = ''
        if in_plane_mode == 'a31-reference':
            equation_blocker = A31_HY_DISPLAY_REASON
        elif in_plane_mode == 'equation' and not reference_assumed and calculated_force_status == ILLUSTRATIVE_CALCULATION:
            equation_blocker = ('Matched installed rotor thrust T (N, NASA CR-166536 pp. A-24–A-25)'
                                if assumed_thrust else 'Source-backed operating inputs are required for equation H/Y.')
        elif in_plane_mode == 'equation' and not reference_assumed:
            equation_blocker = inputs.report_geometry_unresolved
        h_calc, y_calc, force_audit = calculate_xv15_in_plane_forces(
            state, xi=xi, mu=advance_ratio, lambda_zero=lambda_zero, p_hat=p_hat, q_hat=q_hat,
            tip_speed=tip_speed, radius=radius, density=density, solidity=solidity, delta3_tan=delta3_tan,
            derived=derived, derivation_audit=derivation_audit, force_status=calculated_force_status,
            allow_illustrative_hy=illustrative_mode, disabled_reason=equation_blocker)
        force_audit['in_plane_state_assumptions'] = state.assumptions
        audit.update({f'{side}_{name}': value for name, value in force_audit.items()})
        h_source = y_source = operating_point.in_plane_force_source or source
        h_status = y_status = operating_point.in_plane_force_status
        force_source = WIND_MAST_FORCE_SOURCE + ' and p. A-31, Section 10'
        if illustrative_mode:
            force_source = f'{ILLUSTRATIVE_HY_SOURCE} | CR-166536 Sections 9–10 equation form'
        if reference_assumed:
            force_source += f' | ASSUMED input source {state.reference_input_source}'
        if assumed_thrust:
            selected_force_assumptions.append('Axial thrust is illustrative or assumed.')
        used_nasa_force = False
        if h is None and h_calc is not None:
            h, h_source, h_status = h_calc, force_source, calculated_force_status
            used_nasa_force = True
        if y is None and y_calc is not None:
            y, y_source, y_status = y_calc, force_source, calculated_force_status
            used_nasa_force = True
        if used_nasa_force and state.assumptions:
            selected_force_assumptions.append(state.assumptions)
        if any(value is not None and illustrative_rotor_status(status) for value, status in ((h, h_status), (y, y_status))):
            selected_force_assumptions.append('Selected mast-axis H/Y include illustrative or assumed inputs.')
        missing.extend(f'{side} mast-axis {name} (in-plane {axis} force) for C_RF'
                       for value, name, axis in ((h, 'H', 'longitudinal'), (y, 'Y', 'lateral')) if value is None)
        forces_known = None not in (t, h, y)
        coefficient_status = (ASSUMED_REFERENCE_CALCULATION if reference_assumed else ILLUSTRATIVE_CALCULATION
                              if any(map(illustrative_rotor_status, (operating_point.t_status, h_status, y_status)))
                              else 'CALCULATED')
        denominator = derivation_audit['in_plane_dn_n']
        if source and forces_known and denominator is not None:
            # The A-38 scan shows the prime on Omega, as in the A-20 DN.
            force_coefficient = rotor_input_number(math.hypot(t, h, y) / denominator)
            if force_coefficient is None:
                missing.append(f'{side} finite rotor force coefficient')
        audit.update({f'{side}_{key}': value for key, value in (
            ('beta_m_deg', mast_angle_deg),
            ('beta_m_status', ('CALCULATED' if mast_angle_source else 'PROVIDED')
             if mast_angle_deg is not None else 'UNAVAILABLE'),
            ('beta_m_source', mast_angle_source or 'Supplied rotor mast angle'),
            ('cg_to_hub_x_m', x), ('cg_to_hub_y_m', y_offset), ('cg_to_hub_z_m', z),
            ('cg_to_hub_status', offset_status), ('cg_to_hub_source', arm_source if offset_status != 'UNAVAILABLE' else ''),
            ('hub_u_body_mps', u_hb), ('hub_v_body_mps', v_hb), ('hub_w_body_mps', w_hb),
            ('hub_velocity_body_status', 'UNAVAILABLE' if (u_hb, v_hb, w_hb) == (None, None, None) else
             'PARTIAL' if None in (u_hb, v_hb, w_hb) else hub_velocity_calculated_status),
            ('hub_velocity_body_source', hub_body_source), ('hub_velocity_body_reason', hub_body_reason),
            ('hub_u_mast_mps', hub_u), ('hub_v_mast_mps', hub_v), ('hub_w_mast_mps', hub_w),
            ('hub_velocity_status', 'UNAVAILABLE' if (hub_u, hub_v, hub_w) == (None, None, None) else
             'PARTIAL' if None in (hub_u, hub_v, hub_w) else hub_velocity_calculated_status),
            ('hub_velocity_source', hub_mast_source), ('hub_velocity_reason', hub_mast_reason),
            ('wind_azimuth_rad', xi), ('wind_azimuth_status', 'CALCULATED' if xi is not None else 'UNAVAILABLE'),
            ('wind_azimuth_source', WIND_MAST_AZIMUTH_SOURCE),
            ('wind_azimuth_reason', '' if xi is not None else
             'Undefined at zero mast-plane speed' if mast_plane_speed == 0 else
             'Finite mast-plane U_HM and V_HM required'),
            ('wind_mast_flow_assumptions', wind_mast_assumptions),
            ('in_plane_effective_tip_speed_mps', tip_speed),
            ('in_plane_effective_tip_speed_status', speed_status if tip_speed is not None else 'UNAVAILABLE'),
            ('in_plane_effective_tip_speed_source', 'NASA CR-166536 p. A-20, Omega prime × R'),
            ('rotor_shaft_tip_speed_mps', shaft_tip_speed),
            ('rotor_shaft_tip_speed_status', speed_status if shaft_tip_speed is not None else 'UNAVAILABLE'),
            ('rotor_shaft_tip_speed_source', 'NASA CR-166536 p. A-21, shaft Ω × R'),
            ('rotor_rotational_tip_mach', shaft_tip_mach),
            ('rotor_tip_mach', tip_mach),
            ('rotor_tip_mach_status', speed_status if tip_mach is not None else 'UNAVAILABLE'),
            ('rotor_tip_mach_source', 'NASA CR-166536 p. A-21, MTIP from V_T, effective Ω′R, β_m and speed of sound'),
            ('rotor_tip_mach_reason', ', '.join(tip_mach_missing) if tip_mach_missing else
             '' if tip_mach is not None else 'Finite MTIP required'),
            ('in_plane_lambda_zero', lambda_zero),
            ('in_plane_lambda_zero_status', speed_status if lambda_zero is not None else 'UNAVAILABLE'),
            ('in_plane_lambda_zero_source', 'NASA CR-166536 p. A-20, -W_HM / (Omega prime × R)'),
            ('wind_mast_p_hat', p_hat), ('wind_mast_q_hat', q_hat),
            ('wind_mast_rates_status', speed_status if None not in (p_hat, q_hat) else 'UNAVAILABLE'),
            ('wind_mast_rates_source', 'NASA CR-166536 pp. A-16–A-17, local rates / Omega prime'),
            ('rotor_rpm', rpm), ('rotor_omega_rad_s', omega), ('rotor_omega_effective_rad_s', omega_effective),
            ('rotor_rpm_status', operating_point.rpm_status if rpm is not None else 'UNAVAILABLE'),
            ('rotor_rpm_source', operating_point.rpm_source or source),
            ('rotor_omega_status', speed_status if omega is not None else 'UNAVAILABLE'),
            ('rotor_omega_source', 'Operating RPM × 2π/60'),
            ('rotor_speed_status', speed_status if omega_effective is not None else
             'PARTIAL / SHAFT SPEED ONLY' if omega is not None else 'UNAVAILABLE'),
            ('rotor_omega_effective_source', 'NASA CR-166536 p. A-16'),
            ('rotor_t_n', t), ('rotor_h_n', h), ('rotor_y_n', y),
            ('rotor_t_status', operating_point.t_status if t is not None else 'UNAVAILABLE'),
            ('rotor_t_source', operating_point.t_source or source),
            ('rotor_t_reason', '' if t is not None else 'Requires operating-point axial thrust T in newtons for this rotor'),
            ('rotor_h_status', h_status if h is not None else 'UNAVAILABLE'),
            ('rotor_h_source', h_source if h is not None else MAST_FORCE_ROTATION_SOURCE),
            ('rotor_y_status', y_status if y is not None else 'UNAVAILABLE'),
            ('rotor_y_source', y_source if y is not None else MAST_FORCE_ROTATION_SOURCE),
            ('rotor_force_status', 'COMPLETE' if forces_known else 'UNAVAILABLE'),
            ('advance_ratio_status', speed_status if advance_ratio is not None else 'UNAVAILABLE'),
            ('advance_ratio_source', 'NASA CR-166536 p. A-20'),
            ('force_coefficient_status', coefficient_status if force_coefficient is not None else 'UNAVAILABLE'),
            ('force_coefficient_source', 'NASA CR-166536 p. A-38, using effective Omega prime'),
        )})
        for frame, velocities, equation in (
            ('body', (u_hb, v_hb, w_hb),
             'NASA CR-166536 pp. A-18–A-19, V_hub = V_cg + body_rates × offset'),
            ('mast', (hub_u, hub_v, hub_w),
             'NASA CR-166536 pp. A-18–A-19, side-specific body-to-mast transformation'),
        ):
            for axis, value in zip(('u', 'v', 'w'), velocities):
                audit_rotor_value(
                    audit, f'{side}_hub_{axis}_{frame}_mps', value, 'm/s', equation,
                    reason='' if value is not None else
                    'Requires CG velocity and nonzero body-rate/arm terms' if frame == 'body' else
                    'Requires applicable mast angles and body hub velocity terms',
                )
        # Transpose each A-18/A-19 body-to-mast rotation for its local
        # force vector (-H, Y, -T), in forward/right/down body axes.
        transform_source = (
            'NASA CR-166536 pp. A-10, A-13, A-18–A-19, transposed body-to-mast axes'
        )
        thrust_term = (t, 'mast T', operating_point.t_source or source, operating_point.t_status)
        h_term = (h, 'mast H', h_source, h_status)
        y_term = (y, 'mast Y', y_source, y_status)
        missing_beta = [] if mast_angle_deg is not None else ['mast angle β_m']
        fx_terms = () if missing_beta else ((sin_beta, *thrust_term), (-cos_beta, *h_term))
        fx = project_load(fx_terms, missing_beta)
        axial_x = project_load(fx_terms[:1], missing_beta)
        missing_cant = []
        if phi_deg is None:
            missing_cant.append('lateral mast tilt φ_m')
        elif not (inputs.lateral_mast_tilt_source or source):
            missing_cant.append('source for lateral mast tilt φ_m')
        if missing_cant:
            fy, fz = (project_load((), missing_cant),) * 2
        else:
            def tilted_force(axial_weight, lateral_weight):
                # Zero lateral cant isolates the lateral mast load from T and H.
                lateral = ((lateral_weight, *y_term),)
                if axial_weight == 0:
                    return project_load(lateral, ())
                if missing_beta:
                    return project_load(lateral, missing_beta)
                return project_load(((axial_weight * cos_beta, *thrust_term),
                                     (axial_weight * sin_beta, *h_term), *lateral), ())

            fy = tilted_force(sign * sin_phi, sign * cos_phi)
            fz = tilted_force(-cos_phi, sin_phi)
        if mast_angle_deg == 90:
            axial_y = axial_z = project_load((), ())
        elif missing_beta or missing_cant:
            axial_y = axial_z = project_load((), missing_beta + missing_cant)
        else:
            axial_y = project_load(((sign * sin_phi * cos_beta, *thrust_term),), ())
            axial_z = project_load(((-cos_phi * cos_beta, *thrust_term),), ())

        def force_arm_moment(terms):
            weighted_forces = []
            missing_arms = []
            for direction, arm, arm_axis, force, force_axis in terms:
                value, load_status, reason = force
                if arm == 0 and arm_source:
                    continue
                label = f'body {force_axis} force'
                if reason:
                    label += f' ({reason})'
                if arm is not None and arm_source:
                    weight = direction * arm
                elif value == 0:
                    # A sourced zero load contributes zero at any hub
                    # location. Keep the force's provenance in the moment.
                    weight = 1
                else:
                    missing_arms.append(f'sourced CG-to-hub body {arm_axis}')
                    continue
                weighted_forces.append((weight, value, label, transform_source, load_status))
            return project_load(weighted_forces, missing_arms)

        def cg_moment_components(forward, right, down):
            return (
                force_arm_moment(((1, y_offset, 'y', down, 'down'), (-1, z, 'z', right, 'right'))),
                force_arm_moment(((1, z, 'z', forward, 'forward'), (-1, x, 'x', down, 'down'))),
                force_arm_moment(((1, x, 'x', right, 'right'), (-1, y_offset, 'y', forward, 'forward'))),
            )

        arm_equation = 'NASA CR-166536 pp. A-18–A-19 and A-222, signed CG-to-hub arms, r × F'
        if arm_source and any(arm is not None for arm in (x, y_offset, z)):
            arm_equation += ' | Arm source: ' + arm_source
        for name, (value, load_status, reason), units, equation in (
            ('rotor_body_forward_force_n', fx, 'N', transform_source + ', T sin β_m − H cos β_m'),
            ('rotor_body_right_force_n', fy, 'N',
             transform_source + ', s[(T cos β_m + H sin β_m) sin φ_m + Y cos φ_m], s=-1 left, +1 right'),
            ('rotor_body_down_force_n', fz, 'N',
             transform_source + ', −(T cos β_m + H sin β_m) cos φ_m + Y sin φ_m'),
            ('rotor_body_forward_axial_contribution_n', axial_x, 'N', transform_source + ', T sin β_m'),
            ('rotor_body_right_axial_contribution_n', axial_y, 'N', transform_source + ', s T cos β_m sin φ_m'),
            ('rotor_body_down_axial_contribution_n', axial_z, 'N', transform_source + ', −T cos β_m cos φ_m'),
        ):
            audit_rotor_value(audit, f'{side}_{name}', value, units, equation,
                              status=load_status, reason=reason)
        for suffix, components in (('arm_moment_nm', (fx, fy, fz)),
                                   ('axial_arm_contribution_nm', (axial_x, axial_y, axial_z))):
            for axis, (value, status, reason), formula in zip(
                PHASE2_MOMENT_AXES, cg_moment_components(*components), ('y F_z − z F_y', 'z F_x − x F_z', 'x F_y − y F_x'),
            ):
                audit_rotor_value(audit, f'{side}_rotor_cg_{axis}_{suffix}', value, 'N·m',
                                  f'{arm_equation}, {formula}', status=status, reason=reason)
        audit[f'mu_{side}'] = advance_ratio
        audit[f'c_rf_{side}'] = force_coefficient
        coefficient_dependencies = ', '.join(label for value, label in (
            (t, 'T'), (h, 'H'), (y, 'Y'), (density, 'air density'), (radius, 'rotor radius'),
            (tip_speed, 'effective rotor angular speed'),
        ) if value is None)
        audit[f'{side}_force_coefficient_reason'] = (
            '' if force_coefficient is not None else f'Missing or invalid: {coefficient_dependencies}'
            if coefficient_dependencies else 'Requires sourced forces and a finite normalization')
        audit[f'{side}_rotor_h_reason'] = '' if h is not None else force_audit.get('nasa_rotor_h_n_reason', '')
        audit[f'{side}_rotor_y_reason'] = '' if y is not None else force_audit.get('nasa_rotor_y_n_reason', '')
        audit[f'{side}_advance_ratio_reason'] = (
            '' if advance_ratio is not None else 'Requires mast-axis U, V and positive effective tip speed')
        audit[f'{side}_in_plane_lambda_zero_reason'] = (
            '' if lambda_zero is not None else 'Requires mast-axis W and positive effective tip speed')
        audit[f'{side}_in_plane_effective_tip_speed_reason'] = (
            '' if tip_speed is not None else 'Requires positive effective rotor speed and radius')
        audit[f'{side}_rotor_rpm_reason'] = '' if rpm is not None else 'Requires finite positive operating RPM'
        audit[f'{side}_rotor_speed_reason'] = (
            '' if omega_effective is not None else 'Requires shaft RPM, body rates and applicable mast angles')
    audit.update(hub_geometry_status=(' / '.join(dict.fromkeys(status for _, status, _ in hub_arms))
                                      if geometry_known else 'UNAVAILABLE'),
                 hub_geometry_source=(' | '.join(dict.fromkeys(arm_source for _, _, arm_source in hub_arms))
                                      if geometry_known else ''), hub_geometry_note='')
    if not geometry_known:
        effect = ('Zero body rates eliminate the hub-offset velocity terms.' if zero_body_rates else
                  'Required for body-rate corrections to hub velocity and μ.')
        audit['hub_geometry_note'] = geometry_blocker or f'Need {HUB_GEOMETRY_NEEDED}. {effect}'
    force_assumptions = ' '.join(dict.fromkeys(selected_force_assumptions))
    audit['rotor_flow_assumptions'] = force_assumptions
    resolved = XV15RotorFlow(source, audit['c_rf_left'], audit['c_rf_right'], audit['mu_left'], audit['mu_right'],
                             force_assumptions)
    return resolved, audit, missing


@dataclass(frozen=True)
class XV15WingPylonPolar:
    """NASA report inputs for one fixed flap/flaperon setting."""

    flap_pair: tuple
    lift_tables: tuple
    drag_tables: tuple
    rotor_wing_induction: tuple | None = None
    lift_table_error: str = ''
    drag_table_error: str = ''

    source = 'NASA CR-166536 Appendix B'
    status = 'NASA REPORT DATA / FREESTREAM ESTIMATE'
    user_source = None
    lookup_filename = 'xv15_wing_pylon_{}_lookup.csv'
    wing_alpha_source = 'NASA CR-166536 p. 25 and Appendix A pp. A-49–A-55, A-70'
    induction_source = 'NASA CR-166536 Appendix B p. B-33'
    # GTRS area documented in NASA TM-4448, Appendix A, citing CR-166536.
    reference_area_m2 = 181.0 * 0.09290304

    @classmethod
    def read_tables(cls, coefficient, flap_pair=None):
        path = DATA_DIR / cls.lookup_filename.format(coefficient)
        value_column = f'{coefficient}_wp'
        required_columns = ('alpha_w_deg', 'beta_m_deg', 'flap_deg', 'flaperon_deg',
                            'mach_min', 'mach_max', value_column, 'source_document',
                            'source_table', 'printed_page', 'data_status', 'notes')
        blocks = {}
        with path.open(encoding='utf-8-sig', newline='') as stream:
            reader = csv.DictReader(stream)
            missing_columns = [column for column in required_columns if column not in (reader.fieldnames or ())]
            if missing_columns:
                raise ValueError(f'{path.name} is missing required columns: {", ".join(missing_columns)}')
            for row in reader:
                try:
                    alpha, mast, flap, flaperon, mach_min, mach_max = (
                        float(row[column]) for column in
                        ('alpha_w_deg', 'beta_m_deg', 'flap_deg', 'flaperon_deg', 'mach_min', 'mach_max'))
                    row_flaps = (flap, flaperon)
                    if flap_pair is not None and row_flaps != flap_pair:
                        continue
                    if not all(map(math.isfinite, (alpha, mast, flap, flaperon, mach_min, mach_max))):
                        raise ValueError('AoA, mast, flap/flaperon and Mach bounds must be finite')
                    if not (0 <= mast <= 90 and 0 <= mach_min <= mach_max):
                        raise ValueError('expected mast in [0, 90] degrees and nonnegative ordered Mach bounds')
                    table, page = row['source_table'], row['printed_page']
                    if not table or not page:
                        raise ValueError('source table and printed page are required')
                    value_text = (row[value_column] or '').strip()
                    value = None if row['data_status'] == 'unavailable' or not value_text else float(value_text)
                    if value is not None and (not math.isfinite(value) or coefficient == 'cd' and value < 0):
                        raise ValueError('coefficient must be finite and drag must be nonnegative')
                    key = (table, page, mast, row_flaps, (mach_min, mach_max))
                    values = blocks.setdefault(key, {})
                    if alpha in values and values[alpha] != value:
                        raise ValueError(f'conflicting cells at {alpha:g}° in table {table}, p. {page}')
                    values[alpha] = value
                except (TypeError, ValueError) as exc:
                    raise ValueError(f'{path.name} line {reader.line_num} — {exc}') from exc
        return tuple((*key, values) for key, values in blocks.items())

    @classmethod
    def load(cls, flap_pair):
        try:
            data = runpy.run_path(str(DATA_DIR / 'xv15_wing_pylon_data.py'))
        except OSError:
            data = {}  # The coefficient tables remain usable without the wake correction.
        tables = {}
        errors = {}
        for name in ('cl', 'cd'):
            filename = cls.lookup_filename.format(name)
            try:
                tables[name] = cls.read_tables(name, flap_pair)
                flap, flaperon = flap_pair
                errors[name] = ('' if tables[name] else
                                f'{filename} has no rows for flap {flap:g}° and flaperon {flaperon:g}°')
            except FileNotFoundError:
                tables[name] = ()
                errors[name] = f'Missing lookup file {DATA_DIR / filename}'
            except (OSError, ValueError, csv.Error) as exc:
                tables[name] = ()
                errors[name] = f'Could not read {filename} — {exc}'
        return cls(flap_pair, tables['cl'], tables['cd'], data.get('ROTOR_WING_INDUCTION'),
                   errors['cl'], errors['cd'])

    def rotor_flow_correction(self, beta_deg, rotor_flow):
        """Return the p. 25 wing AoA correction in radians, with its input audit."""
        rotor_flow = rotor_flow if rotor_flow is not None else XV15RotorFlow('')
        source = rotor_flow.source.strip() if isinstance(rotor_flow.source, str) else ''
        inputs = {}
        missing = []
        for key, value, label in (
            ('c_rf_left', rotor_flow.left_force_coefficient, 'left rotor force coefficient C_RFL'),
            ('c_rf_right', rotor_flow.right_force_coefficient, 'right rotor force coefficient C_RFR'),
            ('mu_left', rotor_flow.left_advance_ratio, 'left mast-plane advance ratio mu_L'),
            ('mu_right', rotor_flow.right_advance_ratio, 'right mast-plane advance ratio mu_R'),
        ):
            value = rotor_input_number(value)
            if value is None or value < 0:
                missing.append(label)
                value = None
            inputs[key] = value
        if any(value is not None for value in inputs.values()) and not source:
            missing.append('source for the supplied rotor coefficients and advance ratios')
        flow_status = ILLUSTRATIVE_ROTOR_FLOW if rotor_flow.assumptions else 'SOURCE-BACKED'
        inputs.update(rotor_flow_source=source, rotor_flow_status='UNAVAILABLE' if missing else flow_status,
                      rotor_flow_assumptions=rotor_flow.assumptions,
                      rotor_wing_induction=None, rotor_wing_induction_status='UNAVAILABLE',
                      rotor_wing_induction_source='', rotor_advance_ratio_mean=None,
                      rotor_advance_ratio_for_correction=None)

        if self.rotor_wing_induction is None:
            missing.append('rotor-to-wing constants K_XRW, X_RW0, X_RW1 and X_RW2')
        else:
            k_xrw, x_rw0, x_rw1, x_rw2 = self.rotor_wing_induction
            inputs['rotor_wing_induction_source'] = self.induction_source
            if beta_deg is not None:
                inputs.update(rotor_wing_induction=x_rw0 + beta_deg * (x_rw1 + beta_deg * x_rw2),
                              rotor_wing_induction_status='CALCULATED FROM SOURCE-BACKED CONSTANTS')
        if beta_deg is None:
            missing.append('common left/right nacelle angle in [0, 90] deg for NASA mast angle beta_m')
        if None not in (inputs['mu_left'], inputs['mu_right']) and source:
            # A-70 §4.B.3 gives the left/right mean. Fig. A4-2 covers wake immersion.
            inputs['rotor_advance_ratio_mean'] = 0.5 * inputs['mu_left'] + 0.5 * inputs['mu_right']
        if missing:
            return None, inputs, missing

        # The squared denominator follows p. 25. A-55 gives radians.
        mu_floor = max(inputs['rotor_advance_ratio_mean'], 0.15)
        inputs['rotor_advance_ratio_for_correction'] = mu_floor
        rotor_force_coefficient_sum = inputs['c_rf_right'] + inputs['c_rf_left']
        correction_rad = (k_xrw * inputs['rotor_wing_induction']
                          * rotor_force_coefficient_sum / (mu_floor * mu_floor))
        if not math.isfinite(correction_rad):
            return None, inputs, ['finite NASA wing AoA rotor-flow correction']
        return correction_rad, inputs, missing

    @staticmethod
    def coefficient_tables(tables, beta, mach):
        return tuple(block for block in tables if block[2] == beta and block[4][0] <= mach <= block[4][1])

    @staticmethod
    def mach_band_text(band):
        low, high = band
        return f'{low:g}' if low == high else f'{low:g}–{high:g}'

    @staticmethod
    def shared_mach_bands(first_sources, last_sources):
        return {band for _, _, band in first_sources} & {band for _, _, band in last_sources}

    @classmethod
    def coefficient_grid(cls, tables, beta, mach):
        samples = {}
        for table, page, _, _, mach_range, values in cls.coefficient_tables(tables, beta, mach):
            for angle, value in values.items():
                entries = samples.setdefault(angle, {})
                if value is not None:
                    entries.setdefault(value, set()).add((table, page, mach_range))
        return samples

    @classmethod
    def sample(cls, tables, alpha, beta, mach):
        """Evaluate one coefficient on its original AoA grid."""
        samples = cls.coefficient_grid(tables, beta, mach)
        angles = sorted(samples)
        index = bisect_left(angles, alpha)
        if index < len(angles) and angles[index] == alpha:
            entries = samples[alpha]
            if len(entries) == 1:
                value, sources = next(iter(entries.items()))
                return value, sources, (alpha,)
            return None
        if not 0 < index < len(angles):
            return None
        lower, upper = angles[index - 1:index + 1]
        if len(samples[lower]) != 1 or len(samples[upper]) != 1:
            return None
        first, first_sources = next(iter(samples[lower].items()))
        last, last_sources = next(iter(samples[upper].items()))
        common_bands = cls.shared_mach_bands(first_sources, last_sources)
        if not common_bands:
            return None
        fraction = (alpha - lower) / (upper - lower)
        sources = {source for source in first_sources | last_sources if source[2] in common_bands}
        return first + fraction * (last - first), sources, (lower, upper)

    def evaluate(self, alpha, beta, mach, *, allow_partial=False, trace=None):
        """Evaluate the report tables, optionally recording each coefficient's provenance."""
        if trace is not None:
            trace['wing_pylon_lookup_query'] = 'QUERIED'
        flap, flaperon = self.flap_pair
        if not 0 <= beta <= 90:
            return None, f'Requested mast angle {beta:g}° is outside report coverage [0, 90] deg'
        # CR-166536 p. 25 calls for mast-angle interpolation. Evaluate AoA
        # on each eligible endpoint first, then blend at the requested mast angle.
        masts = (beta,) if beta in (0, 90) else (0, 90)
        table_data = (('CL', self.lift_tables, self.lift_table_error), ('CD', self.drag_tables, self.drag_table_error))
        coefficient_samples = {name: [self.sample(tables, alpha, mast, mach) for mast in masts]
                               for name, tables, _ in table_data}
        missing = {name: next((mast for mast, sample in zip(masts, samples) if sample is None), None)
                   for name, samples in coefficient_samples.items()}
        gaps_by_coefficient = {name: mast for name, mast in missing.items() if mast is not None}
        status = 'NASA REPORT DATA'
        reasons = {}
        for name, tables, file_error in table_data:
            if name not in gaps_by_coefficient:
                continue
            if file_error:
                reasons[name] = file_error
                continue
            missing_mast = gaps_by_coefficient[name]
            grid = self.coefficient_grid(tables, missing_mast, mach)
            defined = sorted(angle for angle, samples in grid.items() if len(samples) == 1)
            if not grid:
                valid_bands = sorted({block[4] for block in tables if block[2] == missing_mast})
                coverage = ('Mach outside supported bands ' + ', '.join(map(self.mach_band_text, valid_bands))
                            if valid_bands else 'No matching flap/flaperon and mast table rows')
            elif defined:
                coverage = f'defined AoA span [{defined[0]:g}, {defined[-1]:g}] deg'
                angles = sorted(grid)
                index = bisect_left(angles, alpha)
                if alpha in grid:
                    bracket = (alpha,)
                else:
                    bracket = angles[index - 1:index + 1] if 0 < index < len(angles) else ()
                gaps = [f'{angle:g}' for angle in bracket if len(grid[angle]) != 1]
                if gaps:
                    coverage += '. Blank or conflicting AoA row(s) at ' + ', '.join(gaps) + ' deg'
                elif not bracket:
                    coverage += '. Request is outside the AoA grid'
                elif len(bracket) == 2 and not self.shared_mach_bands(
                        next(iter(grid[bracket[0]].values())), next(iter(grid[bracket[1]].values()))):
                    coverage += '. The bracketing AoA rows have no common Mach band'
            else:
                coverage = 'All matching AoA cells are blank or conflicting'
            reasons[name] = (f'NASA report {name} unavailable at AoA {alpha:.6g} deg, '
                             f'Mach {mach:.6g}, flap {flap:g}° and flaperon {flaperon:g}° '
                             f'— required table mast {missing_mast:g} deg '
                             f'(requested mast {beta:.6g} deg). {coverage}')
        rejected = reasons and (not allow_partial or len(reasons) == len(coefficient_samples))

        def axes(aoa):
            return ' and '.join(axis for axis, used in (('AoA', aoa), ('mast angle', len(masts) == 2)) if used)

        def table_pages(mast_sources):
            return sorted({f'Table {table} p. {page}' for sources in mast_sources
                           for table, page, _ in sources})

        coefficients, sources = [], []
        aoa_interpolated = False
        for name, tables, _ in table_data:
            samples = coefficient_samples[name]
            if trace is not None:
                mast_sources = [sample[1] if sample is not None else
                                {(table, page, band) for table, page, _, _, band, _ in
                                 self.coefficient_tables(tables, mast, mach)}
                                for mast, sample in zip(masts, samples)]
                bands = []
                for mast, matches in zip(masts, mast_sources):
                    ranges = sorted({band for _, _, band in matches})
                    bands.append(f'{mast:g}° mast — ' + (' / '.join(map(self.mach_band_text, ranges)) or 'no matching band'))
                reason = reasons.get(name, '')
                if rejected and not reason:
                    reason = f'The paired NASA lookup also requires {next(iter(reasons))}.'
                interpolation = '' if reason else axes(any(len(sample[2]) == 2 for sample in samples))
                rows = [] if reason else [
                    f"{mast:g}° mast, AoA " + ' and '.join(f'{angle:g}°' for angle in sample[2])
                    for mast, sample in zip(masts, samples)
                ]
                prefix = f'{name.lower()}_lookup_'
                trace.update({prefix + key: value for key, value in (
                    ('kind', 'unavailable' if reason else 'interpolated' if interpolation else 'exact'),
                    ('csv', self.lookup_filename.format(name.lower())),
                    ('source', ', '.join(table_pages(mast_sources))),
                    ('rows', ' | '.join(rows)),
                    ('mach_band', ' | '.join(bands)),
                    ('interpolation', interpolation),
                    ('reason', reason),
                )})
            if name in gaps_by_coefficient:
                coefficients.append(None)
                continue
            value = samples[0][0]
            if len(samples) == 2:
                value += (beta / 90) * (samples[1][0] - value)
            coefficients.append(value)
            pages = table_pages(sample[1] for sample in samples)
            sources.append(f'{name} ' + ', '.join(pages))
            aoa_interpolated |= any(len(sample[2]) == 2 for sample in samples)
        if rejected:
            return None, '; '.join(reasons.values()) if allow_partial else next(iter(reasons.values()))
        interpolation = axes(aoa_interpolated)
        if interpolation:
            status += ' / INTERPOLATED (' + interpolation + ')'
        table_mast = masts[0] if len(masts) == 1 else None
        return (coefficients, status, self.source + ' — ' + '; '.join(sources), table_mast), '; '.join(reasons.values())


def transition_wing_forces(state, aircraft, environment, polar, *, rotor_flow=None, illustrative_rotor_flow=False,
                           body_velocity_mode='calculate', takeoff=None, use_phase1_thrust=False,
                           pitch_audit=None, legacy_level_pitch=True, allow_assumed_hy=True,
                           hy_mode=None, allow_illustrative_hy=False, hy_reference=None):
    """Heading-aligned inertial plane. Lift points toward up at gamma = 0.

    V_air = V_ground - V_wind. Gamma = atan2(up, forward). With nose-up
    attitude positive, fuselage AoA is pitch minus gamma. The NASA lookup
    requires the rotor-corrected wing AoA. The demonstration loads remain planar.
    """
    nasa = isinstance(polar, XV15WingPylonPolar)
    skip_body_velocity = body_velocity_mode == 'skip'
    area = polar.reference_area_m2 if nasa else aircraft.wing_area_m2
    pitch = state.pitch_attitude_deg
    if isinstance(pitch, bool) or not isinstance(pitch, (int, float)) or not math.isfinite(pitch):
        pitch = None
    if pitch_audit is None:
        pitch_audit = dict(pitch_attitude_deg=pitch,
                           pitch_attitude_status='UNAVAILABLE' if pitch is None else 'USER-PRESCRIBED',
                           pitch_attitude_source='' if pitch is None else 'Phase 2 pitch input',
                           pitch_attitude_reason=PHASE2_MISSING_PITCH if pitch is None else '')
    pitch_status = pitch_audit['pitch_attitude_status']
    pitch_reason = pitch_audit['pitch_attitude_reason']
    pitch_basis = 'USER-PRESCRIBED PITCH' if pitch_status == 'USER-PRESCRIBED' else pitch_status
    heading_deg = rotor_input_number(state.heading_deg)
    row = dict(wind_speed_mps=environment.windspeed, wind_from_deg=environment.winddirection,
               wind_forward_mps=None, wind_east_mps=None, wind_cross_plane_mps=None, air_forward_mps=None,
               air_up_mps=None, airspeed_mps=None, air_relative_velocity_status='UNAVAILABLE',
               heading_deg=heading_deg, heading_source='TMPE Phase 2 fixed aircraft heading',
               heading_status='PRESCRIBED' if heading_deg is not None else 'UNAVAILABLE',
               gamma_deg=None, gamma_status='UNAVAILABLE',
               fuselage_alpha_deg=None, fuselage_alpha_rad=None, fuselage_alpha_status='UNAVAILABLE',
               wing_alpha_deg=None, wing_alpha_rad=None, wing_alpha_status='UNAVAILABLE', wing_alpha_source='',
               alpha_deg=None, q_pa=None,
               cl=None, cd=None, lift_n=None, drag_n=None, wing_forward_n=None, wing_up_n=None,
               air_density_kg_m3=environment.air_density, wing_area_m2=aircraft.wing_area_m2,
               wing_incidence_deg=aircraft.wing_incidence_deg, aero_reference_area_m2=area,
               cl_lookup_kind='unavailable', cd_lookup_kind='unavailable',
               aero_coefficient_source='UNAVAILABLE',
               aero_reference_area_source=('XML wing area 169 ft²' if not nasa else
                                           '181 ft² from additional existing source NASA TM-4448 Appendix A, citing CR-166536'),
               aero_source=SIMPLIFIED_TRANSITION_LABEL if polar is None else polar.source,
               aero_user_source=None if polar is None else polar.user_source, aero_validation='UNVALIDATED',
               aero_status='UNAVAILABLE', aero_reason='', **pitch_audit)
    if nasa:
        flap, flaperon = polar.flap_pair
        row.update(beta_m_deg=None, table_mast_deg=None,
                   mach=None, flap_deg=flap, flaperon_deg=flaperon,
                   rotor_flow_correction_deg=None, rotor_flow_correction_rad=None,
                   rotor_flow_correction_status='UNAVAILABLE',
                   wing_alpha_source=polar.wing_alpha_source, wing_alpha_missing_inputs='',
                   wing_pylon_lookup_query='NOT QUERIED',
                   wing_pylon_lookup_status='UNAVAILABLE / WING AOA REQUIRED')
    invalid_flow_inputs = []
    for label, value, minimum in (
        ('Wind speed', environment.windspeed, 0),
        ('Wind FROM direction', environment.winddirection, None),
        ('Aircraft heading', heading_deg, None),
        ('Forward velocity', state.forward_velocity_mps, None),
        ('Vertical velocity', state.vertical_velocity_mps, None),
    ):
        try:
            require_finite(label, value, minimum)
        except (TypeError, ValueError):
            invalid_flow_inputs.append(label)
    forward = up = speed = None
    density = rotor_input_number(environment.air_density)
    _, wind, air = transition_flow_vectors(state, environment)
    row.update(wind_down_mps=wind[2], air_down_mps=air[2])
    if not invalid_flow_inputs:
        _, wind_east, _ = wind_velocity_ned(environment.windspeed, environment.winddirection)
        wind_forward, wind_cross_plane, _ = wind
        forward = state.forward_velocity_mps - wind_forward
        up = state.vertical_velocity_mps
        speed = math.hypot(forward, up)
        row.update(wind_forward_mps=wind_forward, wind_east_mps=wind_east,
                   wind_cross_plane_mps=wind_cross_plane, air_forward_mps=forward,
                   air_up_mps=up, airspeed_mps=speed, air_relative_velocity_status='CALCULATED')
        if speed > FLOW_EPS_MPS:
            gamma = math.atan2(up, forward)
            row.update(gamma_deg=math.degrees(gamma), gamma_status='CALCULATED')
            if pitch is not None:
                fuselage_alpha = math.radians(pitch) - gamma
                row.update(fuselage_alpha_deg=math.degrees(fuselage_alpha), fuselage_alpha_rad=fuselage_alpha,
                           fuselage_alpha_status='CALCULATED FROM ' + pitch_basis)
        if density is not None and math.isfinite(density) and density >= 0:
            row['q_pa'] = .5 * density * speed**2
    mast_angles = tuple(90 - angle if angle is not None and 0 <= angle <= 90 else None
                        for angle in (rotor_input_number(state.left_nacelle_angle_deg),
                                      rotor_input_number(state.right_nacelle_angle_deg)))
    beta = mast_angles[0] if mast_angles[0] == mast_angles[1] else None
    row.update(beta_m_deg=beta, beta_m_status='CALCULATED' if beta is not None else 'UNAVAILABLE',
               beta_m_source='90° minus the common Phase 2 nacelle angle')
    spatial_speed = math.hypot(*air) if state.spatial_flow and None not in air else None
    if rotor_flow is None or skip_body_velocity:
        rotor_flow = transition_rotor_inputs(
            state, aircraft, illustrative=illustrative_rotor_flow and allow_assumed_hy,
            environment=environment, takeoff=takeoff,
            use_phase1_thrust=use_phase1_thrust, body_velocity_mode=body_velocity_mode)
    if hy_reference is not None:
        rotor_flow, reference_audit = apply_phase2_hy_reference(
            hy_reference, rotor_flow, state, environment, mast_angles, row, takeoff)
        row.update(reference_audit)
    builtin_spatial_flow = isinstance(rotor_flow, XV15RotorInputs) and rotor_flow.source == SPATIAL_ROTOR_FLOW_SOURCE
    if skip_body_velocity:
        body = (None, None, None)
        body_reason = BODY_VELOCITY_SKIP_REASON
    else:
        body = rotor_flow.body_velocity_mps if builtin_spatial_flow else transition_body_air_velocity(state, air)
        if None in air:
            body_reason = 'Requires finite ground velocity, heading and wind inputs.'
        elif pitch is None:
            body_reason = pitch_reason + ' | Full body-axis velocity requires pitch.'
        else:
            body_reason = ''
    u, _, w = body
    if spatial_speed is not None and None not in (u, w):
        row.update(fuselage_alpha_deg=None, fuselage_alpha_rad=None, fuselage_alpha_status='UNAVAILABLE')
        if math.hypot(u, w) > FLOW_EPS_MPS:
            fuselage_alpha = math.atan2(w, u)
            row.update(fuselage_alpha_deg=math.degrees(fuselage_alpha), fuselage_alpha_rad=fuselage_alpha,
                       fuselage_alpha_status=('CALCULATED FROM BODY AIRFLOW' if pitch_status == 'USER-PRESCRIBED' else
                                              'CALCULATED FROM BODY AIRFLOW / ' + pitch_basis))
        if nasa and density is not None and density >= 0:
            row['q_pa'] = 0.5 * density * (u * u + w * w)
    if nasa and pitch is None:
        row['q_pa'] = None
    provider_coefficients = not isinstance(rotor_flow, XV15RotorInputs)
    if not provider_coefficients:
        rotor_flow, input_audit, rotor_missing = calculate_xv15_rotor_flow(
            rotor_flow, aircraft, beta, pitch, forward, up, density, rotor_mast_angles_deg=mast_angles,
            mast_angle_source='90° minus the rotor nacelle angle in Phase 2', temperature_c=environment.temperature,
            cg_airspeed_mps=spatial_speed, in_plane_mode=hy_mode, allow_illustrative_hy=allow_illustrative_hy)
        row.update(input_audit)
        row['rotor_flow_missing_inputs'] = ', '.join(rotor_missing)
        if not builtin_spatial_flow:
            for axis in 'uvw':
                for suffix in ('mps', 'status', 'source'):
                    key = f'body_{axis}_{suffix}'
                    row['rotor_input_' + key] = input_audit[key]
    else:
        # A provider can supply effective wing-correction quantities without
        # replacing the independently calculated external airflow audit.
        _, input_audit, _ = calculate_xv15_rotor_flow(
            transition_rotor_inputs(state, aircraft, environment=environment), aircraft, beta, pitch, forward,
            up, density, rotor_mast_angles_deg=mast_angles, temperature_c=environment.temperature,
            cg_airspeed_mps=spatial_speed, in_plane_mode=hy_mode, allow_illustrative_hy=allow_illustrative_hy)
        row.update(input_audit)
        row['rotor_flow_input_note'] = ('Provider supplies C_RF and μ for wing correction. '
                                       'Reported external airflow uses the Phase 2 scenario.')
    row.update(transition_body_velocity_audit(body, body_reason, pitch_audit['pitch_attitude_source']))
    if skip_body_velocity:
        row.update(skipped_transition_rotor_audit())
        row['rotor_flow_missing_inputs'] = BODY_VELOCITY_SKIP_REASON
    row.update(transition_environment_audit(environment))
    if invalid_flow_inputs and not nasa:
        row['aero_reason'] = f'{invalid_flow_inputs[0]} is missing or invalid'
        return row
    if polar is None:
        cl, cd = SIMPLIFIED_TRANSITION_CL, SIMPLIFIED_TRANSITION_CD
        row.update(cl=cl, cd=cd, cl_lookup_kind='illustrative constant' if cl is not None else 'unavailable',
                   cd_lookup_kind='illustrative constant' if cd is not None else 'unavailable',
                   aero_coefficient_source=f'PRESCRIBED SOFTWARE TEST — CL={cl}, CD={cd}')
        for label, value, valid in (
            ('Air density', row['q_pa'], row['q_pa'] is not None),
            ('Wing reference area', area, area is not None and area > 0),
            ('Assumed CL', cl, cl is not None),
            ('Assumed CD', cd, cd is not None and cd >= 0),
        ):
            if not valid or not math.isfinite(value):
                row['aero_reason'] = f'{label} is missing or invalid'
                return row
        lift = row['q_pa'] * area * cl
        drag = row['q_pa'] * area * cd
        row.update(lift_n=lift, drag_n=drag, wing_forward_n=-drag, wing_up_n=lift,
                   aero_status='ILLUSTRATIVE / SOFTWARE-TEST ASSUMPTIONS')
        return row
    if nasa:
        sound_speed = speed_of_sound_mps(environment.temperature)
        mach_speed = spatial_speed if state.spatial_flow else speed
        if mach_speed is not None and sound_speed is not None:
            row['mach'] = mach_speed / sound_speed
        if skip_body_velocity:
            row.update(fuselage_alpha_deg=None, fuselage_alpha_rad=None, fuselage_alpha_status='UNAVAILABLE',
                       q_pa=None, aero_first_blocker=BODY_VELOCITY_SKIP_REASON, aero_reason=BODY_VELOCITY_SKIP_REASON,
                       wing_alpha_missing_inputs=BODY_VELOCITY_SKIP_REASON,
                       rotor_flow_status='UNAVAILABLE', rotor_flow_correction_reason=BODY_VELOCITY_SKIP_REASON)
            return row
        correction, rotor_audit, correction_missing = polar.rotor_flow_correction(beta, rotor_flow)
        if provider_coefficients:
            for side in ('left', 'right'):
                for field in ('mu', 'c_rf'):
                    key = f'{field}_{side}'
                    rotor_audit[f'wing_correction_{key}'] = rotor_audit.pop(key)
        row.update(rotor_audit)
        illustrative = bool(rotor_flow.assumptions)
        uses_assumed_reference = any(row.get(f'{side}_force_coefficient_status') == ASSUMED_REFERENCE_CALCULATION
                                     for side in ('left', 'right')) and not provider_coefficients
        flow_basis = ASSUMED_REFERENCE_CALCULATION if uses_assumed_reference else ILLUSTRATIVE_ROTOR_FLOW
        row['rotor_flow_correction_reason'] = ', '.join(correction_missing)
        if correction is not None:
            row.update(rotor_flow_correction_rad=correction, rotor_flow_correction_deg=math.degrees(correction),
                       rotor_flow_correction_status=(flow_basis if illustrative else
                                                     'CALCULATED FROM SOURCE-BACKED INPUTS'))
        missing = correction_missing
        if invalid_flow_inputs:
            missing.extend(invalid_flow_inputs)
        elif pitch is not None and row['fuselage_alpha_rad'] is None:
            missing.append('sufficient body chord-plane airspeed for fuselage AoA')
        if pitch is None:
            missing.append(pitch_reason + ' | Required for fuselage AoA and body U/W')
        if missing:
            row['wing_alpha_missing_inputs'] = ', '.join(dict.fromkeys(missing))
            row['aero_reason'] = 'NASA-corrected wing AoA unavailable. Missing or invalid: ' + row['wing_alpha_missing_inputs']
            if invalid_flow_inputs:
                row['aero_first_blocker'] = invalid_flow_inputs[0]
            elif pitch is None:
                row['aero_first_blocker'] = pitch_reason
            elif row['fuselage_alpha_rad'] is None:
                row['aero_first_blocker'] = 'Nonzero body chord-plane airspeed for fuselage AoA'
            else:
                row['aero_first_blocker'] = missing[0]
            return row
        alpha_rad = row['fuselage_alpha_rad'] - correction
        alpha = math.degrees(alpha_rad)  # Appendix B table lookup uses degrees.
        if not math.isfinite(alpha):
            row['aero_reason'] = 'NASA-corrected wing AoA unavailable. Expected a finite result.'
            return row
        row.update(wing_alpha_deg=alpha, wing_alpha_rad=alpha_rad, alpha_deg=alpha,
                   wing_alpha_status=(flow_basis if illustrative else
                                      'CALCULATED FROM SOURCE-BACKED ROTOR INPUTS AND ' + pitch_basis))
        if row['mach'] is None:
            row['wing_pylon_lookup_status'] = 'UNAVAILABLE / MACH REQUIRED'
            row['aero_reason'] = 'A finite air temperature above absolute zero is required for Mach'
            return row
        selected, reason = polar.evaluate(alpha, beta, row['mach'], allow_partial=state.spatial_flow, trace=row)
        if selected is None:
            row['wing_pylon_lookup_status'] = 'UNAVAILABLE / COVERAGE CHECK FAILED'
            row['aero_reason'] = reason
            return row
        coefficients, lookup_status, row['aero_source'], table_mast = selected
        row['aero_coefficient_source'] = row['aero_source']
        if illustrative:
            lookup_status = flow_basis + ' / ' + lookup_status.replace(
                'NASA REPORT DATA', 'REPORT TABLE LOOKUP')
        if table_mast is not None:
            row['table_mast_deg'] = table_mast
        if reason:
            row.update(cl=coefficients[0], cd=coefficients[1], aero_reason=reason,
                       wing_pylon_lookup_status=lookup_status + ' / PARTIAL COEFFICIENT COVERAGE')
            return row
        row['wing_pylon_lookup_status'] = lookup_status
        if not illustrative_rotor_flow:
            row.update(cl=coefficients[0], cd=coefficients[1],
                       aero_status=lookup_status + ' / COEFFICIENT LOOKUP')
            return row
        row['aero_status'] = lookup_status + ' / FREESTREAM ESTIMATE'
    else:
        if pitch is None and not legacy_level_pitch:
            row.update(aero_reason='User-polar wing AoA requires pitch. ' + pitch_reason,
                       aero_first_blocker=pitch_reason)
            return row
        if row['gamma_deg'] is None:
            row['aero_reason'] = 'Flight-path angle and AoA undefined at insufficient planar airspeed'
            return row
        incidence = aircraft.wing_incidence_deg
        if incidence is None or not math.isfinite(incidence):
            row['aero_reason'] = 'Wing incidence unavailable'
            return row
        fuselage_alpha = row['fuselage_alpha_deg']
        alpha = incidence + (fuselage_alpha if fuselage_alpha is not None else -row['gamma_deg'])
        basis = ('ASSUMED LEVEL ATTITUDE' if pitch is None else
                 'PRESCRIBED PITCH' if pitch_status == 'USER-PRESCRIBED' else pitch_status)
        row.update(wing_alpha_deg=alpha, alpha_deg=alpha,
                   wing_alpha_status=f'APPROXIMATE / USER POLAR / {basis}',
                   wing_alpha_source='Geometric AoA with XML wing incidence for the user polar')
        coefficients = polar.coefficients(alpha)
        if coefficients is None:
            row['aero_reason'] = f'AoA outside table range [{polar.rows[0][0]}, {polar.rows[-1][0]}] deg'
            return row
        kind = 'user table exact' if any(alpha == point[0] for point in polar.rows) else 'user table interpolated'
        row.update(cl_lookup_kind=kind, cd_lookup_kind=kind, aero_coefficient_source=polar.source,
                   cl_lookup_source=polar.source, cd_lookup_source=polar.source,
                   cl_lookup_interpolation='AoA' if kind == 'user table interpolated' else '',
                   cd_lookup_interpolation='AoA' if kind == 'user table interpolated' else '')
        row['aero_status'] = polar.status
    row['cl'], row['cd'] = coefficients
    if row['q_pa'] is None or area is None or not math.isfinite(area) or area <= 0:
        row.update(aero_status='UNAVAILABLE', aero_reason='Air density or wing reference area unavailable or invalid')
        return row
    lift, drag = (row['q_pa'] * area * coefficient for coefficient in coefficients)
    sine, cosine = up / speed, forward / speed
    row.update(lift_n=lift, drag_n=drag, wing_forward_n=-lift * sine - drag * cosine,
               wing_up_n=lift * cosine - drag * sine)
    return row


PRESCRIBED_TRANSITION = 'PRESCRIBED KINEMATIC / ILLUSTRATIVE / UNVALIDATED'
DEFAULT_TAKEOFF_DURATION_S = 10.0
DEFAULT_CONVERSION_DURATION_S = 12.0
DEFAULT_FORWARD_FLIGHT_DURATION_S = 20.0
CONVERSION_STATE_ASSUMPTION = (
    'The angle schedule holds the Phase 1 ending position and velocity fixed, with no force or motion calculation.'
)
LONGITUDINAL_3DOF_BLOCKER = 'Total pitching moment about the operating CG and matched pitch inertia through conversion are unavailable.'
PHASE2_BODY_AXES = ('forward', 'right', 'down')
PHASE2_MOMENT_AXES = ('roll', 'pitch', 'yaw')
PHASE2_MOTION_SOURCE = 'NASA CR-166536 pp. 11, 43 and A-189–A-222 (Euler equations, accelerations and load sums)'
PHASE2_ATTITUDE_BLOCKER = 'Requires matched conversion CG and inertia, total CG moments, and control histories.'
PHASE2_BLOCKER_GROUPS = (
    ('initial_state', 'Initial state'), ('attitude', 'Pitch/attitude'),
    ('hub_airflow', 'External hub airflow'), ('induced_inflow', 'Rotor-induced inflow λᵢ'),
    ('in_plane_forces', 'Rotor H/Y forces'), ('rotor', 'Rotor inflow and H/Y'),
    ('airframe', 'Wing/airframe forces'),
    ('cg', 'CG arms'), ('moments', 'Moments/inertia'), ('controls', 'Controls'),
)


def transition_hy_first_blocker(row):
    if row.get('phase2_hy_mode') not in ('equation', 'illustrative'):
        return ''
    for side in ('left', 'right'):
        for axis in 'hy':
            blockers = row.get(f'{side}_nasa_rotor_{axis}_first_blockers', '')
            if blockers:
                return blockers.partition(' | ')[0]
    return ''


def transition_blocker_audit(row, *, start_blocker=''):
    """Report the upstream gate before attributing downstream gaps to missing inputs."""
    def available(key, status_key):
        status = row.get(status_key, '')
        return rotor_input_number(row.get(key)) is not None and status not in ('UNAVAILABLE', 'UNRESOLVED')

    pitch = (row.get('pitch_attitude_reason') or PHASE2_MISSING_PITCH) if row.get('pitch_attitude_deg') is None else ''
    flow_disabled = row.get('body_velocity_reason') == BODY_VELOCITY_SKIP_REASON
    if start_blocker or flow_disabled or pitch:
        row.update({f'blocker_{group}': '' for group, _ in PHASE2_BLOCKER_GROUPS})
        if start_blocker:
            group, reason = 'initial_state', start_blocker
        elif flow_disabled:
            group, reason = 'hub_airflow', BODY_VELOCITY_SKIP_REASON
        else:
            group, reason = 'attitude', pitch
        row[f'blocker_{group}'] = reason
        row['pitch_enabled_quantities'] = ''
        downstream = 'full body and hub airflow, μ, λ₀, ξ, induced inflow, H/Y'
        if row.get('aero_selected_model') != 'constants':
            downstream += ', AoA and CL/CD lookup'
        row['phase2_blocked_calculations'] = downstream
        return reason
    missing_thrust = [f'{side} mast-axis T' for side in ('left', 'right') if row.get(f'{side}_rotor_t_n') is None]
    missing_hy = [f'{side} mast-axis {axis}' for side in ('left', 'right') for axis in 'HY'
                  if row.get(f'{side}_rotor_{axis.lower()}_n') is None]
    flow_inputs = [label for key, label in (
        ('wind_speed_mps', 'Wind speed'), ('wind_from_deg', 'Wind FROM bearing'),
        ('left_beta_m_deg', 'Left mast angle'), ('right_beta_m_deg', 'Right mast angle'),
        ('left_rotor_rpm', 'Left shaft RPM'), ('right_rotor_rpm', 'Right shaft RPM'), ('rotor_radius_m', 'Rotor radius'),
    ) if row.get(key) is None]
    enabled, hub, induced, in_plane = [], [], [], []
    scenario_hub_flow = 'rotor_input_body_u_mps' not in row
    body_axes = ', '.join(axis.upper() for axis in 'uvw' if row.get(f'body_{axis}_mps') is not None)
    if body_axes:
        enabled.append('CG body air-relative ' + body_axes)
    if row.get('fuselage_alpha_rad') is not None:
        enabled.append('fuselage angle of attack')
    if flow_inputs:
        hub.append('Missing external-flow inputs: ' + ', '.join(flow_inputs))
    if row.get('body_velocity_reason'):
        hub.append(row['body_velocity_reason'])
    if row.get('body_rate_geometry_blocker'):
        hub.append(row['body_rate_geometry_blocker'])
    missing_rates = ', '.join(axis for axis in 'pqr' if row.get(f'body_{axis}_rad_s') is None)
    if missing_rates:
        hub.append('Missing body rates ' + missing_rates)
    if row.get('lateral_mast_tilt_deg') is None:
        hub.append('Missing lateral mast tilt φₘ')
    for side in ('left', 'right'):
        missing_axes = ', '.join(axis.upper() for axis in 'uvw'
                                 if not available(f'{side}_hub_{axis}_mast_mps', f'{side}_hub_velocity_status'))
        if missing_axes:
            detail = row.get(f'{side}_hub_velocity_reason')
            if not detail or detail != row.get('body_rate_geometry_blocker'):
                hub.append(f'{side.title()} mast-axis hub {missing_axes} (m/s) — '
                           + (detail or 'Requires complete body and mast inputs'))
        elif scenario_hub_flow:
            enabled.append(f'{side} mast-axis hub U, V, W')
        for key, label, base in (
            (f'mu_{side}', 'μ', 'advance_ratio'),
            (f'{side}_in_plane_lambda_zero', 'λ₀', 'in_plane_lambda_zero'),
            (f'{side}_wind_azimuth_rad', 'ξ', 'wind_azimuth'),
        ):
            if not available(key, f'{side}_{base}_status'):
                detail = row.get(f'{side}_{base}_reason')
                if detail:
                    hub.append(f'{side.title()} {label} — {detail}')
            elif scenario_hub_flow:
                enabled.append(f'{side} {label}')
        if row.get(f'{side}_in_plane_induced_inflow') is None:
            reason = row.get(f'{side}_in_plane_induced_convergence_reason') or 'requires matched λ_i or Fig. A1-3 inputs'
            induced.append(f'{side.title()} λᵢ — {reason}')
        missing_forces = [axis for axis in 'hy'
                          if not available(f'{side}_rotor_{axis}_n', f'{side}_rotor_{axis}_status')]
        if missing_forces:
            details = row.get(f'{side}_nasa_in_plane_missing_inputs') or H_BAR_BLOCKER
            labels = '/'.join(missing_forces).upper()
            in_plane.append(f'{side.title()} {labels} — {details}')
    row['pitch_enabled_quantities'] = ' | '.join(enabled)
    groups = dict(
        initial_state='',
        attitude='Dynamic roll, pitch and yaw require a supported attitude solution or histories',
        hub_airflow=' | '.join(hub), induced_inflow=' | '.join(induced), in_plane_forces=' | '.join(in_plane),
        rotor='Missing ' + ', '.join(missing_thrust) + ' at the installed operating point' if missing_thrust else '',
        airframe=' | '.join(filter(None, (
            row.get('aero_first_blocker') or (row.get('aero_reason') if not row.get('wing_alpha_missing_inputs') else ''),
            row.get('wing_freestream_reason'), row.get('wing_wake_reason'),
            row.get('airframe_fuselage_reason', 'Matched fuselage force/moment tables (CR-166536 pp. A-41–A-44)'),
            row.get('airframe_horizontal_tail_reason', 'Stabilizer loads and local wake (CR-166536 pp. A-78–A-88)'),
            row.get('airframe_vertical_tail_reason', 'Fin loads and local wake (CR-166536 pp. A-89–A-102)'),
        ))),
        cg=row.get('body_rate_geometry_blocker') or (
            HUB_GEOMETRY_NEEDED + ' (CR-166536 pp. A-18–A-19). Airframe load application points also require operating-CG arms'
            if row.get('hub_geometry_status') not in ('CALCULATED', 'PROVIDED', 'PROVIDED / CALCULATED', 'CALCULATED / PROVIDED')
            else 'Operating-CG arms to airframe load points are required'),
        moments='Rotor hub couples and complete airframe CG moments (CR-166536 pp. A-31–A-33, 43). '
                'Need a matching conversion inertia tensor including products of inertia (inertia.xml; CR-166536 pp. 42–43)',
        controls='Need per-rotor blade collective/cyclic and flapping or matched operating loads, plus aileron, elevator and rudder '
                 'histories and conversion control mixing (controls.xml, CR-166536 pp. A-21–A-28 and A-123–A-133)',
    )
    if row.get('mass_kg') is None:
        groups['initial_state'] = 'Aircraft operating mass'
    row.update({f'blocker_{group}': groups[group] for group, _ in PHASE2_BLOCKER_GROUPS})
    return (('Aircraft operating mass' if row.get('mass_kg') is None else '')
            or next(iter(hub), '') or next(iter(missing_thrust), '') or transition_hy_first_blocker(row)
            or next(iter(missing_hy), '') or 'Complete installed wing/airframe forces')


def transition_vector(components, label, *, allow_planar=False):
    values = tuple(components)
    if allow_planar and len(values) == 2:
        values = (values[0], 0.0, values[1])
    if len(values) != 3:
        raise ValueError(f'{label} requires three components')
    for value in values:
        require_finite(label, value)
    return values


def known_sum(values):
    """Sum terms in one balance only if every term is available."""
    values = tuple(values)
    return None if None in values else sum(values)


def project_known_components(matrix, vector):
    return tuple(known_sum(weight * value if value is not None else None
                           for weight, value in zip(row, vector) if weight != 0)
                 for row in matrix)


def transition_state_audit(state, environment, start_audit, time):
    ground, air = transition_relative_velocity(state, environment)
    heading = math.radians(state.heading_deg)
    cosine, sine = math.cos(heading), math.sin(heading)
    roll = state.roll_attitude_deg
    row = dict(lateral_distance_m=state.lateral_distance_m, lateral_velocity_mps=state.lateral_velocity_mps,
               north_distance_m=cosine * state.forward_distance_m - sine * state.lateral_distance_m,
               east_distance_m=sine * state.forward_distance_m + cosine * state.lateral_distance_m,
               north_velocity_mps=cosine * ground[0] - sine * ground[1],
               east_velocity_mps=sine * ground[0] + cosine * ground[1], down_velocity_mps=ground[2],
               air_lateral_mps=air[1], spatial_airspeed_mps=None if None in air else math.hypot(*air),
               roll_attitude_deg=roll, roll_attitude_source='Phase 2 roll input' if roll is not None else '',
               roll_attitude_status='USER-PRESCRIBED' if roll is not None else 'UNAVAILABLE',
               heading_deg=state.heading_deg, heading_status=start_audit['phase2_start_heading_source'],
               heading_source=('Phase 2 fixed heading input' if start_audit['phase2_start_heading_source'] == 'USER-PRESCRIBED'
                               else 'TMPE north-aligned default heading'),
               attitude_response_status='UNAVAILABLE', attitude_response_reason=PHASE2_ATTITUDE_BLOCKER,
               fixed_roll_projection_deg=0.0 if roll is None else roll,
               fixed_roll_projection_status='ASSUMED LEVEL' if roll is None else 'USER-PRESCRIBED',
               inertial_state_source='TMPE local north/east/down and fixed heading coordinates',
               body_rate_input_status=('UNAVAILABLE AFTER INITIAL EVALUATION' if None in state.body_rates_rad_s else
                                       start_audit['body_rate_input_status']))
    if time == 0 and state.body_rate_mode == 'initial-only':
        row['initial_rate_p_rad_s'], row['initial_rate_q_rad_s'], row['initial_rate_r_rad_s'] = state.body_rates_rad_s
    return row


def transition_rotor_rate_inputs(inputs, state):
    """Apply explicit airflow-rate options to the per-rotor input snapshot."""
    if state.body_rate_mode not in ('fixed', 'prescribed'):
        return inputs
    options = dict(body_rate_mode=state.body_rate_mode, body_rates_rad_s=state.body_rates_rad_s,
                   body_rates_source=state.body_rates_source)
    if state.illustrative_hub_offsets_m is not None:
        left, right = state.illustrative_hub_offsets_m
        source = 'User-prescribed illustrative Phase 2 CG-to-hub offsets'
        options.update(left_hub_offset_body_m=left, right_hub_offset_body_m=right, illustrative_hub_offsets=True,
                       left_hub_offset_source=source, right_hub_offset_source=source)
    return replace(inputs, **options)


def transition_body_balance(state, row):
    """Audit complete aircraft resultants and independent component loads."""
    rotation = transition_body_rotation(state)
    mass = row['mass_kg']
    zero_rates = (0.0, 0.0, 0.0)
    rates = tuple(row.get(f'body_{axis}_rad_s') for axis in 'pqr')
    gravity = (None,) * 3 if rotation is None else transform(rotation, (0, 0, G))
    ground_body = (None,) * 3 if rotation is None else transform(rotation, transition_ground_velocity(state))
    coupling = (None,) * 3
    if rates == zero_rates:
        coupling = zero_rates
    elif None not in (*rates, *ground_body):
        p, q, r = rates
        u, v, w = ground_body
        coupling = (r * v - q * w, p * w - r * u, q * u - p * v)

    euler_rates = (None, None, None)
    if state.pitch_attitude_deg is not None and None not in rates:
        pitch = math.radians(state.pitch_attitude_deg)
        roll = math.radians(state.roll_attitude_deg or 0.0)
        p, q, r = rates
        pitch_rate = q * math.cos(roll) - r * math.sin(roll)
        if abs(math.cos(pitch)) > 1e-12:
            yaw_rate = (q * math.sin(roll) + r * math.cos(roll)) / math.cos(pitch)
            euler_rates = (p + yaw_rate * math.sin(pitch), pitch_rate, yaw_rate)
        else:
            euler_rates = (None, pitch_rate, None)

    for axis, letter, weight_accel, rate_accel, velocity in zip(PHASE2_BODY_AXES, 'xyz', gravity, coupling, ground_body):
        rotor_key = f'rotor_body_{axis}_force_n'
        rotor = known_sum(row.get(f'{side}_{rotor_key}') for side in ('left', 'right'))
        aero = row.get(f'airframe_body_{axis}_force_n')
        total = known_sum((rotor, aero))
        components = {
            'wing freestream base lift': row.get(f'wing_freestream_lift_body_force_{letter}_n'),
            'wing freestream base drag': row.get(f'wing_freestream_drag_body_force_{letter}_n'),
            'wing aileron lift': row.get(f'wing_aileron_lift_body_force_{letter}_n'),
            'spinner drag': row.get(f'spinner_body_force_{letter}_n'),
            'pylon sideslip drag': row.get(f'pylon_sideslip_body_force_{letter}_n'),
            'fuselage extra drag': row.get(f'fuselage_extra_drag_body_force_{letter}_n'),
            'fixed gear pod drag': row.get(f'gear_pod_drag_body_force_{letter}_n'),
        }
        for side in ('left', 'right'):
            force = row.get(f'{side}_{rotor_key}')
            if force is not None:
                components[f'{side} rotor'] = force
            else:
                components[f'{side} rotor axial thrust only'] = row.get(f'{side}_rotor_body_{axis}_axial_contribution_n')
        present = {name: value for name, value in components.items() if value is not None}
        weight_force = None if None in (mass, weight_accel) else mass * weight_accel
        reason = '; '.join(filter(None, (
            'Both rotor body components are required' if rotor is None else '',
            'Wing/pylon, fuselage, tail and installed wake load coverage incomplete' if aero is None else '',
        )))
        row.update({f'total_{rotor_key}': rotor, f'body_gravity_{letter}_n': weight_force,
                    f'body_gravity_{letter}_mps2': weight_accel, f'body_rate_coupling_{letter}_mps2': rate_accel,
                    f'total_body_f{letter}_n': total, f'total_body_f{letter}_n_status': 'UNAVAILABLE' if total is None else 'CALCULATED',
                    f'total_body_f{letter}_n_reason': reason, f'total_body_f{letter}_n_source': PHASE2_MOTION_SOURCE,
                    f'available_body_f{letter}_subtotal_n': sum(present.values()) if present else None,
                    f'available_body_f{letter}_subtotal_components': '; '.join(present),
                    f'net_body_f{letter}_n': known_sum((total, weight_force)),
                    f'body_ground_{letter}_mps': velocity,
                    f'body_ground_{letter}_derivative_mps2': None if None in (total, mass, weight_accel, rate_accel) or mass <= 0
                    else total / mass + weight_accel + rate_accel})
    for axis, letter, euler_rate in zip(PHASE2_MOMENT_AXES, 'xyz', euler_rates):
        arm_key = f'rotor_cg_{axis}_arm_moment_nm'
        rotor_arm = known_sum(row.get(f'{side}_{arm_key}') for side in ('left', 'right'))
        components = {
            'left rotor force arm': row.get(f'left_{arm_key}'), 'right rotor force arm': row.get(f'right_{arm_key}'),
            'wing pitching coefficient': row.get(f'wing_pitch_only_body_moment_{letter}_nm'),
            'wing static sideslip': row.get(f'wing_sideslip_body_moment_{letter}_nm'),
        }
        present = {name: value for name, value in components.items() if value is not None}
        row.update({f'total_{arm_key}': rotor_arm, f'total_body_{axis}_moment_nm': None,
                    f'available_body_{axis}_moment_subtotal_nm': sum(present.values()) if present else None,
                    f'available_body_{axis}_moment_subtotal_components': '; '.join(present),
                    f'total_body_{axis}_moment_nm_status': 'UNAVAILABLE',
                    f'total_body_{axis}_moment_nm_source': PHASE2_MOTION_SOURCE,
                    f'total_body_{axis}_moment_nm_reason': 'Requires rotor hub couples and complete airframe moments about the operating CG.',
                    f'{axis}_euler_rate_diagnostic_rad_s': euler_rate,
                    f'{axis}_angular_acceleration_rad_s2': None})
    row.update(body_motion_equations_source=PHASE2_MOTION_SOURCE, six_dof_status='UNAVAILABLE',
               six_dof_reason=PHASE2_ATTITUDE_BLOCKER)


def transition_airframe_loads(environment, row, polar):
    body_velocity = tuple(row[f'body_{axis}_mps'] for axis in 'uvw')
    nasa = isinstance(polar, XV15WingPylonPolar)
    induced_keys = tuple(f'{side}_in_plane_induced_velocity_mps' for side in ('left', 'right'))
    return calculate_airframe_loads(
        None if None in body_velocity else body_velocity,
        rotor_input_number(environment.air_density, positive=True), row.get('beta_m_deg'),
        polar.flap_pair if nasa else None, tuple(row.get(key) for key in induced_keys),
        row.get('wing_alpha_rad') if nasa else None, row.get('cl') if nasa else None,
        row.get('cd') if nasa else None, None, mach=row.get('mach'),
        rotor_induced_source='; '.join(dict.fromkeys(str(row[f'{key}_source']) for key in induced_keys
                                                     if row.get(f'{key}_source'))),
        wing_flow_status=row.get('aero_status', ''),
        rotor_force_coefficients=tuple(row.get(f'wing_correction_c_rf_{side}', row.get(f'c_rf_{side}'))
                                      for side in ('left', 'right')))


def transition_demo_force_inputs(row, *, nasa):
    """Describe what the planar balance includes and what the load audit leaves open."""
    entries = []
    for side in ('left', 'right'):
        thrust_source = row.get(f'{side}_rotor_t_source', '')
        for axis in 'thy':
            prefix = f'{side}_rotor_{axis}'
            value = row.get(f'{prefix}_n') if nasa or axis != 't' else row[f'{side}_thrust_n']
            if value is None:
                status = 'UNAVAILABLE'
            elif axis == 't' and (not nasa or thrust_source.startswith('Held Phase 1 axial thrust')):
                status = f'HELD from Phase 1 ({value:g} N, planar balance input)'
            else:
                role = 'planar balance input' if nasa else 'diagnostic only, excluded from planar balance'
                status = f"{row[f'{prefix}_status']} ({value:g} N, {role})"
            if axis in 'hy' and not nasa and value is None:
                status += ' and excluded from planar balance'
            entries.append(f'{side.title()} rotor {axis.upper()} — {status}')

    for name in ('lift', 'drag'):
        status = 'UNAVAILABLE' if row[f'{name}_n'] is None else row['aero_status']
        entries.append(f'Wing {name} — {status}')
    weight = 'UNAVAILABLE' if row['aircraft_weight_n'] is None else 'CALCULATED from ASSUMED fixed XML design gross mass'
    entries.append(f'Weight — {weight}')
    for label, key in (
        ('Wake-immersed wing loads', 'wing_wake_status'), ('Wing sideslip loads', 'wing_lateral_status'),
        ('Complete fuselage loads', 'airframe_fuselage_status'),
        ('Horizontal tail loads', 'airframe_horizontal_tail_status'),
        ('Vertical tail loads', 'airframe_vertical_tail_status'),
        ('Spinner drag', 'spinner_status'), ('Pylon sideslip drag', 'pylon_sideslip_status'),
        ('Pylon interference drag', 'pylon_interference_status'),
        ('Fuselage extra drag and gear pod drag', 'fuselage_drag_component_status'),
    ):
        entries.append(f'{label} — {row[key]} (excluded from planar balance)')
    aileron_lift = row['wing_aileron_lift_n']
    aileron_status = 'UNAVAILABLE' if aileron_lift is None else f'CALCULATED ({aileron_lift:g} N)'
    entries.append(f'Wing aileron lift — {aileron_status} (excluded from planar balance)')
    entries.append('Ground effect and complete aircraft side force and CG moments — '
                   'UNAVAILABLE and excluded from planar balance')
    return ' | '.join(entries)


def nacelle_angles_at_time(start_angles, end_angles, time, duration_s):
    if time == duration_s:
        return end_angles
    fraction = time / duration_s
    return tuple(None if start is None else start + fraction * (end - start)
                 for start, end in zip(start_angles, end_angles))


def checkpoint_targets(duration_s):
    return (2.5 * step for step in range(1, math.ceil(duration_s / 2.5)))


def animation_state_fields(state):
    """Copy the retained state in TMPE's heading-aligned frame."""
    return dict(simulation_time_s=state.elapsed_s, height_agl_m=state.height_agl_m,
                forward_distance_m=state.forward_distance_m, lateral_distance_m=state.lateral_distance_m,
                forward_velocity_mps=state.forward_velocity_mps, lateral_velocity_mps=state.lateral_velocity_mps,
                vertical_velocity_mps=state.vertical_velocity_mps, pitch_attitude_deg=state.pitch_attitude_deg,
                roll_attitude_deg=state.roll_attitude_deg, heading_deg=state.heading_deg,
                left_nacelle_deg=state.left_nacelle_angle_deg, right_nacelle_deg=state.right_nacelle_angle_deg)


def prescribe_nacelle_conversion(handoff, start_angles, end_angles, duration_s, timestep_s, *, capture_animation=False):
    """Sample the angle schedule and carry the original position and velocity through it."""
    conversion = dict(requested_s=duration_s, elapsed_s=0.0, status='BLOCKED', reason='',
                      checkpoints=[])
    try:
        for angle in start_angles:
            validate_transition_angle(angle)
    except ValueError:
        conversion['reason'] = 'Nacelle conversion requires valid left and right starting angles (--transition-start)'
        if capture_animation:
            conversion['animation_frames'] = (dict(
                animation_state_fields(handoff), phase='Conversion', conversion_time_s=0.0,
                conversion_status=conversion['status'], conversion_reason=conversion['reason'],
                trajectory_status='NOT ADVANCED',
            ),)
        return handoff, conversion

    times = {0.0, duration_s}
    for target in checkpoint_targets(duration_s):
        # The prescribed ramp can be sampled directly at the nearest timestep.
        before = target - target % timestep_s
        after = min(before + timestep_s, duration_s)
        times.add(min((before, after), key=lambda time: abs(time - target)))
    for time in sorted(times):
        left, right = nacelle_angles_at_time(start_angles, end_angles, time, duration_s)
        conversion['checkpoints'].append(dict(conversion_time_s=time, left_nacelle_deg=left, right_nacelle_deg=right))
    conversion.update(elapsed_s=duration_s, status='COMPLETED')
    if capture_animation:
        frame = dict(animation_state_fields(handoff), phase='Conversion',
                     conversion_status=conversion['status'], conversion_reason=CONVERSION_STATE_ASSUMPTION,
                     trajectory_status='PRESCRIBED NACELLES / HELD POSITION')
        frames = []
        step, time = 0, 0.0
        while True:
            left, right = nacelle_angles_at_time(start_angles, end_angles, time, duration_s)
            frames.append(dict(frame, simulation_time_s=handoff.elapsed_s + time, conversion_time_s=time,
                               left_nacelle_deg=left, right_nacelle_deg=right))
            if time == duration_s:
                break
            step += 1
            time = min(step * timestep_s, duration_s)
        conversion['animation_frames'] = tuple(frames)
    return replace(handoff, elapsed_s=handoff.elapsed_s + duration_s,
                   left_nacelle_angle_deg=end_angles[0], right_nacelle_angle_deg=end_angles[1]), conversion


def simulate_transition(takeoff, aircraft, environment, polar, duration_s, timestep_s, end_angles, *,
                        pitch_attitude_deg=None, rotor_flow_provider=None, illustrative_rotor_flow=False,
                        heading_deg=None, prescribed_velocity_mps=None, prescribed_start_height_m=None,
                        prescribed_start_angles_deg=None, initial_velocity_mps=None,
                        roll_attitude_deg=None, initial_body_rates_rad_s=None, force_demonstration=None,
                        conversion_duration_s=None, body_rate_mode=None, body_rates_rad_s=None,
                        body_rate_mode_source='', illustrative_hub_offsets_m=None,
                        body_velocity_mode=None, body_velocity_mode_source='',
                        pitch_mode=None, fixed_test_pitch_deg=None, pitch_mode_source='',
                        hy_mode=None, allow_illustrative_hy=False, hy_reference=None, capture_animation=False,
                        handoff_state=None):
    """Integrate available forces or evaluate an explicit constant-velocity schedule.

    A rotor_flow_provider(state, environment) may supply XV15RotorInputs or
    resolved XV15RotorFlow. Velocity inputs are heading-level forward/right/up.
    The two-component kinematic form continues to accept forward/up. Pass
    force_demonstration=False for strict physics or True for the planar
    fixture. None preserves the legacy programmatic fixture selection.
    With conversion_duration_s, prescribe the angle change before the flight
    clock starts and hold the targets in flight. Omit it for the legacy ramp
    during the flight segment. Body-axis air-relative velocity defaults to
    calculate. Use skip to disable the projection and its dependent loads.
    An existing pitch_attitude_deg selects user pitch. Opt into nasa-trim or
    fixed-test with pitch_mode, or use off to leave pitch unavailable.
    NASA trim estimates the initial steady point and is usable while it holds.
    Select equation H/Y, illustrative H/Y or a31-reference display. Omit hy_mode to retain
    the legacy provider precedence for explicitly supplied rotor forces.
    """
    if hy_mode is not None and hy_mode not in PHASE2_HY_MODES:
        raise ValueError('Phase 2 H/Y mode must be equation, illustrative or a31-reference')
    if allow_illustrative_hy:
        if hy_mode == 'a31-reference':
            raise ValueError('Illustrative H/Y inputs require illustrative mode')
        hy_mode = 'illustrative'
    if hy_reference is not None:
        if hy_mode not in (None, 'equation') or illustrative_rotor_flow:
            raise ValueError('H/Y reference inputs require equation mode and their own operating condition')
        hy_mode = 'equation'
    allow_illustrative_hy = hy_mode == 'illustrative'
    explicit_pitch_mode = pitch_mode is not None
    pitch_mode, constant_pitch = select_transition_pitch(pitch_mode, pitch_attitude_deg, fixed_test_pitch_deg)
    legacy_level_pitch = pitch_mode == 'off' and not explicit_pitch_mode
    allow_assumed_hy = pitch_mode == 'user' and hy_mode is None
    if body_velocity_mode is None:
        body_velocity_mode = 'calculate'
        body_velocity_mode_source = body_velocity_mode_source or 'TMPE default'
    elif isinstance(body_velocity_mode, str):
        body_velocity_mode = body_velocity_mode.lower()
    if body_velocity_mode not in BODY_VELOCITY_MODES:
        raise ValueError('Phase 2 body velocity mode must be calculate or skip')
    skip_body_velocity = body_velocity_mode == 'skip'
    use_rotor_provider = rotor_flow_provider is not None and not skip_body_velocity
    require_finite('Phase 2 duration', duration_s, 0)
    require_finite('Timestep', timestep_s, 0)
    if timestep_s == 0:
        raise ValueError('Timestep must be positive')
    if conversion_duration_s is not None:
        require_finite('Nacelle conversion duration', conversion_duration_s, 0)
    left_end, right_end = map(validate_transition_angle, end_angles)
    for label, value in (('roll', roll_attitude_deg), ('heading', heading_deg)):
        if value is not None:
            require_finite(f'Phase 2 {label}', value)
    handoff = initialize_transition(takeoff) if handoff_state is None else handoff_state
    prescribed = prescribed_velocity_mps is not None
    if prescribed and initial_velocity_mps is not None:
        raise ValueError('Supply one Phase 2 velocity, either initial or kinematic')
    velocity = prescribed_velocity_mps if prescribed else initial_velocity_mps
    if velocity is None:
        velocity = (handoff.forward_velocity_mps, handoff.lateral_velocity_mps, handoff.vertical_velocity_mps)
    vx, vy, vz = transition_vector(velocity, 'Phase 2 velocity', allow_planar=True)
    if body_rate_mode not in (None, 'fixed', 'prescribed'):
        raise ValueError('Phase 2 body-rate mode must be fixed or prescribed')
    if body_rates_rad_s is not None:
        if body_rate_mode == 'fixed':
            raise ValueError('Constant Phase 2 body rates require prescribed mode')
        body_rate_mode = 'prescribed'
    if initial_body_rates_rad_s is not None:
        if body_rate_mode is not None:
            raise ValueError('Initial Phase 2 body rates cannot be combined with an airflow body-rate mode')
        body_rate_mode = 'initial-only'
    rate_source = ZERO_RATES_SOURCE
    rates = (0.0, 0.0, 0.0)
    if body_rate_mode == 'prescribed':
        if body_rates_rad_s is None:
            raise ValueError('Prescribed Phase 2 body-rate mode requires constant body rates')
        rates = transition_vector(body_rates_rad_s, 'Phase 2 body rates')
        rate_source = 'Constant user-prescribed Phase 2 airflow rates'
    elif body_rate_mode == 'initial-only':
        rates = transition_vector(initial_body_rates_rad_s, 'Phase 2 initial body rates')
        rate_source = 'TMPE explicit Phase 2 rate input, initial flow evaluation'
    if illustrative_hub_offsets_m is not None:
        if body_rate_mode != 'prescribed':
            raise ValueError('Illustrative Phase 2 CG-to-hub offsets require prescribed body-rate mode')
        if len(illustrative_hub_offsets_m) != 2:
            raise ValueError('Provide illustrative Phase 2 CG-to-hub offsets for both rotors')
        illustrative_hub_offsets_m = tuple(
            transition_vector(offset, f'{side} Phase 2 CG-to-hub offset')
            for side, offset in zip(('Left', 'Right'), illustrative_hub_offsets_m))
    rate_status = 'USER-PRESCRIBED' if body_rate_mode in ('prescribed', 'initial-only') else 'ASSUMED'
    height = handoff.height_agl_m if prescribed_start_height_m is None else prescribed_start_height_m
    require_finite('Phase 2 start height AGL', height, 0)
    left_start, right_start = ((handoff.left_nacelle_angle_deg, handoff.right_nacelle_angle_deg)
                               if prescribed_start_angles_deg is None else
                               tuple(map(validate_transition_angle, prescribed_start_angles_deg)))
    retained_handoff, conversion = handoff, None
    if conversion_duration_s is not None:
        retained_handoff, conversion = prescribe_nacelle_conversion(
            handoff, (left_start, right_start), (left_end, right_end), conversion_duration_s, timestep_s,
            capture_animation=capture_animation)
    nasa = isinstance(polar, XV15WingPylonPolar)
    legacy = force_demonstration is None
    wants_demo = (not nasa or illustrative_rotor_flow) if legacy else force_demonstration
    initial_motion_rates = body_rate_mode == 'initial-only' and any(rates)
    demonstration = wants_demo and not prescribed and not (vy or roll_attitude_deg or initial_motion_rates)
    spatial_flow = (not legacy or prescribed or nasa and not illustrative_rotor_flow or
                    roll_attitude_deg is not None or vy != 0 or body_rate_mode in ('initial-only', 'prescribed'))
    flight_angles = ((left_start, right_start) if conversion is None else
                     (retained_handoff.left_nacelle_angle_deg, retained_handoff.right_nacelle_angle_deg))
    state = replace(retained_handoff, pitch_attitude_deg=constant_pitch, roll_attitude_deg=roll_attitude_deg,
                    heading_deg=0.0 if heading_deg is None else heading_deg, height_agl_m=height,
                    forward_velocity_mps=vx, lateral_velocity_mps=vy, vertical_velocity_mps=vz,
                    left_nacelle_angle_deg=flight_angles[0], right_nacelle_angle_deg=flight_angles[1],
                    body_rates_rad_s=rates, spatial_flow=spatial_flow,
                    body_rate_mode=body_rate_mode, body_rates_source=rate_source,
                    illustrative_hub_offsets_m=illustrative_hub_offsets_m)
    origin = state
    kinematic_source = 'Explicit constant forward/right/up velocity'
    if conversion is None:
        kinematic_source += ' and linear nacelle schedule'
    trajectory_source = (kinematic_source if prescribed else
                         'TMPE planar force demonstration' if demonstration else 'Strict aircraft load audit')
    trajectory_status = (PRESCRIBED_TRANSITION if prescribed else
                         'ILLUSTRATIVE / SOFTWARE-TEST ONLY' if demonstration else 'NOT ADVANCED')
    result = dict(final_state=state, elapsed_s=0.0, requested_s=duration_s, rows=[], simplified=polar is None,
                  status='UNAVAILABLE', reason='', first_blocker='', prescribed=prescribed, force_advanced_axes=(),
                  hy_mode=hy_mode)
    if capture_animation:
        result['animation_wing_force_basis'] = 'body' if nasa and not (demonstration and illustrative_rotor_flow) else 'planar'
    if demonstration:
        if nasa:
            result['force_model'] = 'Planar rotor-force projection, NASA wing-pylon lift/drag and weight.'
        else:
            wing_model = 'constant illustrative CL/CD' if polar is None else 'user polar'
            result['force_model'] = f'Held Phase 1 axial thrust, wing lift/drag ({wing_model}) and weight in a planar balance.'
    coefficient_audit = transition_thrust_coefficient_audit(takeoff)
    fixture = takeoff.get('external_force_provider', False) or any(
        takeoff[side].get('ct_status') == 'ASSUMED' or illustrative_rotor_status(
        takeoff[side].get('source_status') or takeoff[side].get('calibration_status')) for side in ('left', 'right'))
    reduced_phase1_loads = takeoff.get('excluded_loads') is not None
    retains_handoff = all(value is None for value in (
        prescribed_start_height_m, initial_velocity_mps, prescribed_velocity_mps))
    retains_handoff = retains_handoff and (conversion is not None or prescribed_start_angles_deg is None)
    retained_start = 'PHASE 1 RETAINED STATE' if retains_handoff else 'PHASE 2 INITIAL STATE RETAINED'
    result['retained_start'] = retained_start
    handoff_model_status = ('ILLUSTRATIVE / SOFTWARE FIXTURE' if fixture else
                            'REDUCED VERTICAL LOAD MODEL' if reduced_phase1_loads else takeoff['motion']['status'])
    start_audit = dict(phase1_handoff_height_agl_m=handoff.height_agl_m,
                       phase1_handoff_up_mps=handoff.vertical_velocity_mps,
                       phase1_handoff_status=takeoff['motion']['takeoff_status'],
                       phase1_handoff_model_status=handoff_model_status,
                       phase1_handoff_left_nacelle_deg=handoff.left_nacelle_angle_deg,
                       phase1_handoff_right_nacelle_deg=handoff.right_nacelle_angle_deg,
                       phase2_start_height_source=('USER-PRESCRIBED' if prescribed_start_height_m is not None else
                                                   'PHASE 1 RETAINED STATE'),
                       phase2_start_velocity_source=('USER-PRESCRIBED' if prescribed or initial_velocity_mps is not None else
                                                     'PHASE 1 RETAINED STATE'),
                       phase2_start_nacelle_source=('USER-PRESCRIBED' if prescribed_start_angles_deg is not None else
                                                    'PHASE 1 RETAINED STATE'),
                       phase2_requested_mode=('PRESCRIBED KINEMATIC' if prescribed else
                                              'ILLUSTRATIVE PLANAR FORCE DEMONSTRATION' if wants_demo else 'STRICT PHYSICS'),
                       phase2_hy_mode=hy_mode or 'legacy', phase2_allow_illustrative_hy=allow_illustrative_hy,
                       body_velocity_mode=body_velocity_mode.upper(),
                       body_velocity_mode_source=body_velocity_mode_source or 'TMPE Python argument',
                       prescribed_state_axes='forward; right; up' if prescribed else '',
                       pitch_mode=PITCH_MODES[pitch_mode],
                       pitch_mode_source=pitch_mode_source or ('TMPE default' if legacy_level_pitch else
                                                               'TMPE Python argument'),
                       phase2_start_roll_source='USER-PRESCRIBED' if roll_attitude_deg is not None else 'UNAVAILABLE',
                       phase2_start_heading_source='USER-PRESCRIBED' if heading_deg is not None else 'DEFAULTED',
                       phase2_start_rates_source=rate_status, body_rate_mode=body_rate_mode,
                       body_rate_mode_source=body_rate_mode_source or 'Python Phase 2 rate option',
                       body_rate_input_status=rate_status, body_rate_input_source=rate_source,
                       longitudinal_3dof_status='UNAVAILABLE', longitudinal_3dof_reason=LONGITUDINAL_3DOF_BLOCKER)
    start_audit.update({f'phase2_selected_{axis}_rad_s': value for axis, value in zip('pqr', rates)})
    start_audit['aero_selected_model'] = 'nasa' if nasa else 'constants' if polar is None else 'user'
    if nasa:
        start_audit['flap_deg'], start_audit['flaperon_deg'] = polar.flap_pair
    rpm, rpm_source, rpm_status = transition_operating_rpm(aircraft)
    assumptions = ['Wind and density are uniform and held constant.',
                   f'Aircraft mass is held constant. Gravity is {G} m/s² down in the level frame.']
    if conversion is None:
        assumptions.append('Left and right nacelles follow a prescribed linear angle schedule.')
    else:
        result['conversion'] = conversion
        start_audit.update(
            conversion_duration_s=conversion_duration_s, conversion_elapsed_s=conversion['elapsed_s'],
            conversion_status=conversion['status'], conversion_reason=conversion['reason'],
            conversion_state_assumption=CONVERSION_STATE_ASSUMPTION,
            conversion_left_start_deg=left_start, conversion_right_start_deg=right_start,
            conversion_left_target_deg=left_end, conversion_right_target_deg=right_end,
            phase2_requested_duration_s=duration_s,
            phase2_start_nacelle_source=('PRESCRIBED CONVERSION TARGET' if conversion['status'] == 'COMPLETED'
                                         else 'UNAVAILABLE'),
        )
        assumptions.append('Phase 2 starts after conversion and holds both nacelles at their targets.')
    if rpm is not None:
        rpm_basis = 'XML design-hover speed' if rpm_status == HELD_HOVER_RPM_STATUS else 'User-supplied speed'
        assumptions.append(f'{rpm_basis} is held at {rpm:g} rpm per rotor.')
    if heading_deg is None:
        assumptions.append('Heading defaults to 0° true (north).')
    if skip_body_velocity:
        assumptions.append(BODY_VELOCITY_SKIP_REASON)
    else:
        start_audit.update(
            body_velocity_reference=BODY_VELOCITY_REFERENCE,
            body_velocity_axes='Aircraft CG body axes: +U forward, +V right, +W down',
            body_velocity_input_axes='Heading-level forward/right/down. Input aircraft up velocity is negated.',
            body_velocity_units='m/s for velocities. Degrees for heading, pitch, roll and wind FROM bearing.',
            body_velocity_assumptions=(
                'Aircraft ground velocity minus wind velocity, rotated to body axes by the selected pitch and roll. '
                'Heading and wind FROM bearing increase clockwise from north. Wind moves opposite its FROM bearing '
                'with zero vertical wind. Positive pitch is nose-up. Positive roll is right-wing-down. '
                'Heading and roll are held fixed.' + (' Omitted roll is assumed level (0°).' if roll_attitude_deg is None else '')
            ),
        )
    if roll_attitude_deg is None and not skip_body_velocity:
        assumptions.append('Airflow projection uses level roll (0°) when roll is omitted.')
    if body_rate_mode == 'prescribed':
        assumptions.append(PRESCRIBED_RATES_ASSUMPTION)
    elif initial_motion_rates:
        assumptions.append('Supplied nonzero body rates apply at the initial evaluation only. Later rates are unavailable.')
    else:
        assumptions.append('Fixed-rate diagnostic uses p = q = r = 0 rad/s.')
    if pitch_mode == 'nasa-trim':
        assumptions.append(NASA_TRIM_PITCH_STATUS + '. ' + XV15_TRIM_PITCH['TRIM_PITCH_CONDITIONS'] + '.')
    elif pitch_mode == 'fixed-test':
        assumptions.append('Fixed test pitch is held constant as a software assumption.')
    elif pitch_mode == 'user':
        assumptions.append('User-prescribed pitch is held constant. Pitch-dependent loads are unvalidated.')
    if wants_demo and not prescribed:
        assumptions.append('Illustrative software test only. XV-15 aircraft performance is UNVALIDATED. '
                           'The planar integrator advances heading-level forward and up only.')
        if reduced_phase1_loads:
            assumptions.append("Phase 1 load assumptions — " + takeoff['excluded_loads'])
        fixture_details = []
        for side in ('left', 'right'):
            rotor = takeoff[side]
            parameters, bounds = rotor.get('ct_parameters'), rotor.get('pitch_bounds')
            if 'ILLUSTRATIVE' in (rotor.get('calibration_status') or '') and parameters and bounds:
                values = ', '.join(f'{key} = {value:g}' for key, value in parameters.items())
                fixture_details.append(f"Phase 1 collective fixture — {values}. {rotor.get('source', '')}. "
                                       f"{rotor.get('condition', '')}. Pitch input guard {bounds['minimum_deg']:g} to "
                                       f"{bounds['maximum_deg']:g}° ({bounds['basis']}).")
        assumptions.extend(dict.fromkeys(fixture_details))
        if fixture_details:
            pitches = []
            for side in ('left', 'right'):
                pitch = rotor_input_number(takeoff[side].get('theta_deg'))
                pitches.append(f'{side} unavailable' if pitch is None else f'{side} {pitch:g}°')
            assumptions.append('Phase 1 held collective commands — ' + ', '.join(pitches) + '.')
        if not nasa or not use_rotor_provider:
            assumptions.append('Axial T is held per rotor from Phase 1 wherever available. Installed rotor thrust response is unavailable.')
        if not nasa:
            assumptions.append('The axial thrust projection uses nacelle angles in the heading-level plane. '
                               'In-plane rotor H and Y are excluded from this balance.')
        if polar is None:
            assumptions.append(f'Wing uses constant CL = {SIMPLIFIED_TRANSITION_CL:.2f}, CD = {SIMPLIFIED_TRANSITION_CD:.2f}, '
                               'XML wing area, upward lift and rearward drag from planar dynamic pressure.')
        elif not nasa:
            assumptions.append('Wing uses the user polar, XML incidence and the heading-level chord-plane wind projection.' +
                               (' Legacy default uses level pitch only in the user-polar wing formula.'
                                if legacy_level_pitch else ''))
        if illustrative_rotor_flow and rotor_flow_provider is None and not skip_body_velocity and allow_assumed_hy:
            assumptions.append('Legacy rotor-flow fixture explicitly assumes H = Y = 0 N per rotor.')
        if illustrative_rotor_flow and nasa and not skip_body_velocity:
            assumptions.append('The legacy wing model uses the full NASA wing-pylon reference area (181 ft²) '
                               'for planar freestream forces, with the wake footprint omitted.')
            flap, flaperon = polar.flap_pair
            assumptions.append(f'Wing lookup holds flap/flaperon at {flap:g}°/{flaperon:g}°.')
    start_audit['phase2_assumptions'] = ' '.join(assumptions)
    start_audit['selected_ct_application'] = (
        'Phase 1 model. Left/right thrust values are held from Phase 1 for the axial projection. '
        + ('The projection supplies the illustrative planar balance.' if demonstration and not nasa else
           'The projection is diagnostic only.'))
    start_blocker = conversion['reason'] if conversion is not None else ''
    supported_handoff = not (fixture or reduced_phase1_loads) and takeoff['motion']['takeoff_status'] == 'AIRBORNE'
    result['supported_handoff'] = supported_handoff
    if not start_blocker and pitch_mode == 'nasa-trim' and not prescribed and initial_velocity_mps is None:
        _, motion_reason = phase2_trim_airflow(state, environment)
        if motion_reason == NASA_TRIM_VERTICAL_REASON:
            start_blocker = motion_reason
    if not start_blocker and not legacy and (prescribed or not wants_demo) and not supported_handoff:
        missing_start = [flag for value, flag in (
            (prescribed_start_height_m, '--transition-start-height-m'),
            (prescribed_velocity_mps if prescribed else initial_velocity_mps, '--transition-start-velocity'),
        ) if value is None]
        if missing_start:
            basis = ('Phase 1 was an illustrative software fixture' if fixture else
                     'Phase 1 used a reduced vertical load model' if reduced_phase1_loads else 'Phase 1 has no supported airborne state')
            start_blocker = f"Explicit Phase 2 start required ({' and '.join(missing_start)}). {basis}"
    if not start_blocker and not prescribed and (state.height_agl_m <= 0 or
            prescribed_start_height_m is None and takeoff['motion']['takeoff_status'] != 'AIRBORNE'):
        if prescribed_start_height_m is None:
            start_blocker = 'Airborne Phase 1 handoff with positive height AGL'
            result['reason'] = f"Phase 1 ended {takeoff['motion']['takeoff_status']}. {takeoff['motion']['reason']}"
        else:
            start_blocker = 'Force-based start requires positive height AGL'
    if not start_blocker and not legacy and wants_demo and not prescribed and not demonstration:
        start_blocker = 'Planar force demonstration requires zero initial right velocity, roll and body rates'
    start_audit['phase2_start_acceptance_status'] = 'REJECTED' if start_blocker else 'ACCEPTED'
    if start_blocker:
        result.update(final_state=retained_handoff, retained_start='PHASE 1 RETAINED STATE')
        result['first_blocker'] = start_blocker
        result['reason'] = result['reason'] or start_blocker
        preflight = dict(coefficient_audit | start_audit, **transition_environment_audit(environment),
                         audit_record='PREFLIGHT ONLY', phase2_time_s=None, simulation_time_s=retained_handoff.elapsed_s,
                         first_force_blocker=result['first_blocker'],
                         phase2_motion_mode='NOT ADVANCED', force_advanced_axes='',
                         trajectory_status=result['retained_start'], trajectory_source=result['retained_start'],
                         phase2_force_balance_role='UNAVAILABLE FOR MOTION',
                         phase1_axial_projection_role='DIAGNOSTIC ONLY',
                         rotor_model=takeoff['rotor_model'], mass_kg=takeoff['takeoff_mass_kg'],
                         aircraft_transition_status='UNAVAILABLE', force_balance_status='NOT EVALUATED',
                         force_balance_reason=result['reason'],
                         aero_status='UNAVAILABLE', aero_reason=result['reason'],
                         fuselage_alpha_deg=None, wing_alpha_deg=None, cl=None, cd=None,
                         phase2_requested_start_height_m=prescribed_start_height_m,
                         heading_deg=state.heading_deg, heading_status=start_audit['phase2_start_heading_source'],
                         body_u_mps=None, body_v_mps=None, body_w_mps=None, body_velocity_status='NOT EVALUATED')
        preflight.update(phase2_pitch_audit(state, environment, pitch_mode, constant_pitch,
                                            explicit=explicit_pitch_mode, preflight_reason=start_blocker))
        preflight['phase2_start_pitch_source'] = preflight['pitch_attitude_status']
        if conversion is not None:
            preflight.update(left_nacelle_deg=retained_handoff.left_nacelle_angle_deg,
                             right_nacelle_deg=retained_handoff.right_nacelle_angle_deg,
                             height_agl_m=retained_handoff.height_agl_m,
                             forward_distance_m=retained_handoff.forward_distance_m,
                             lateral_distance_m=retained_handoff.lateral_distance_m,
                             forward_velocity_mps=retained_handoff.forward_velocity_mps,
                             lateral_velocity_mps=retained_handoff.lateral_velocity_mps,
                             vertical_velocity_mps=retained_handoff.vertical_velocity_mps)
        if wants_demo and not prescribed:
            preflight['phase2_force_inputs'] = 'NOT EVALUATED — ' + start_blocker
        if prescribed or initial_velocity_mps is not None:
            preflight.update(phase2_requested_start_forward_mps=vx, phase2_requested_start_right_mps=vy,
                             phase2_requested_start_up_mps=vz)
        for side in ('left', 'right'):
            rotor = takeoff[side]
            preflight.update({f'{side}_{key}': value for key, value in (
                ('thrust_n', rotor['value']),
                ('rotor_source', rotor.get('source') or rotor['reason']),
                ('rotor_calibration', rotor.get('source_status', rotor.get('calibration_status', 'UNAVAILABLE'))),
                ('rotor_rpm', rpm), ('rotor_rpm_status', rpm_status), ('rotor_rpm_source', rpm_source),
                ('hub_u_body_mps', None), ('hub_v_body_mps', None), ('hub_w_body_mps', None),
                ('hub_u_mast_mps', None), ('hub_v_mast_mps', None), ('hub_w_mast_mps', None),
                ('in_plane_lambda_zero', None), ('in_plane_induced_inflow', None),
                ('wind_azimuth_rad', None), ('wind_azimuth_status', 'NOT EVALUATED'),
                ('wind_azimuth_source', WIND_MAST_AZIMUTH_SOURCE),
                ('wind_azimuth_reason', result['reason']),
                ('rotor_h_bar_n', None), ('rotor_h_bar_n_status', 'NOT EVALUATED'),
                ('rotor_h_bar_n_source', 'NASA CR-166536 p. A-30, Section 9'),
                ('rotor_y_bar_n', None), ('rotor_y_bar_n_status', 'NOT EVALUATED'),
                ('rotor_y_bar_n_source', 'NASA CR-166536 p. A-31, Section 9'),
                ('rotor_t_n', None), ('rotor_h_n', None), ('rotor_y_n', None),
                ('hub_velocity_status', 'NOT EVALUATED'),
            )})
            preflight[f'mu_{side}'] = preflight[f'c_rf_{side}'] = None
        for key in (*(f'total_body_f{axis}_n' for axis in 'xyz'),
                    *(f'total_body_{axis}_moment_nm' for axis in PHASE2_MOMENT_AXES)):
            preflight.update({key: None, f'{key}_status': 'NOT EVALUATED', f'{key}_reason': start_blocker})
        if skip_body_velocity:
            preflight.update(transition_body_velocity_audit((None, None, None), BODY_VELOCITY_SKIP_REASON))
            preflight.update(skipped_transition_rotor_audit())
        if hy_mode == 'a31-reference':
            preflight.update(XV15_TRIM_BENCHMARK['a31_hy_reference']())
        if hy_reference is not None:
            preflight.update(phase2_hy_reference_source=f'{hy_reference["source"]} ({hy_reference["path"]})',
                             phase2_hy_reference_status='NOT EVALUATED', phase2_hy_reference_reason=start_blocker)
        preflight.update(six_dof_status='UNAVAILABLE', six_dof_reason=PHASE2_ATTITUDE_BLOCKER)
        if nasa:
            preflight.update(wing_pylon_lookup_query='NOT QUERIED', wing_pylon_lookup_status='NOT EVALUATED')
        for name, error in (('cl', polar.lift_table_error if nasa else ''),
                            ('cd', polar.drag_table_error if nasa else '')):
            preflight[f'{name}_lookup_kind'] = 'unavailable'
            preflight[f'{name}_lookup_reason'] = error or start_blocker
        preflight['first_physics_blocker'] = transition_blocker_audit(preflight, start_blocker=start_blocker)
        result['preflight_audit'] = preflight
        return result
    if prescribed:
        final_height = height + vz * duration_s
        if not math.isfinite(final_height) or final_height < 0:
            raise ValueError('Prescribed trajectory must end at a finite height at or above ground')
        if not all(math.isfinite(value * duration_s) for value in (vx, vy)):
            raise ValueError('Prescribed trajectory must end at a finite horizontal position')
    angles = flight_angles
    mass = takeoff['takeoff_mass_kg']
    following_rates = (None, None, None) if initial_motion_rates else rates
    time = 0.0
    step = 0
    landed = False
    trim_start = None
    while True:
        if conversion is None:
            angles = nacelle_angles_at_time(flight_angles, (left_end, right_end), time, duration_s)
            state = replace(state, left_nacelle_angle_deg=angles[0], right_nacelle_angle_deg=angles[1])
        pitch_audit = phase2_pitch_audit(state, environment, pitch_mode, constant_pitch,
                                        explicit=explicit_pitch_mode, trim_start=trim_start)
        if time == 0:
            start_audit['phase2_start_pitch_source'] = pitch_audit['pitch_attitude_status']
        if pitch_mode == 'nasa-trim' and (time == 0 or pitch_audit['pitch_attitude_deg'] is None):
            trim_start = pitch_audit
        state = replace(state, pitch_attitude_deg=pitch_audit['pitch_attitude_deg'])
        row = dict(coefficient_audit | start_audit, audit_record='PHASE 2 EVALUATION',
                   phase2_time_s=time, simulation_time_s=state.elapsed_s, height_agl_m=state.height_agl_m,
                   forward_distance_m=state.forward_distance_m, forward_velocity_mps=state.forward_velocity_mps,
                   vertical_velocity_mps=state.vertical_velocity_mps, mass_kg=mass,
                   aircraft_weight_n=None if mass is None else mass * G, rotor_model=takeoff['rotor_model'],
                   trajectory_status=trajectory_status, trajectory_source=trajectory_source,
                   phase2_motion_mode='PRESCRIBED KINEMATIC' if prescribed else 'NOT ADVANCED',
                   phase2_force_balance_role='DIAGNOSTIC ONLY' if prescribed else 'UNAVAILABLE FOR MOTION',
                   phase1_axial_projection_role=('ILLUSTRATIVE MOTION INPUT' if demonstration and not nasa else 'DIAGNOSTIC ONLY'),
                   force_advanced_axes='; '.join(result['force_advanced_axes']),
                   state_update_dt_s=None, state_update_status='NO OUTGOING STEP',
                   aircraft_transition_status='UNAVAILABLE')
        rotor_vectors = []
        for side, angle in zip(('left', 'right'), angles):
            rotor = takeoff[side]
            vector = rotor_force_body_n(rotor['value'], angle)
            rotor_vectors.append(vector)
            row.update({f'{side}_nacelle_deg': angle, f'{side}_thrust_n': rotor['value'],
                        f'{side}_rotor_forward_n': None if vector is None else vector[0],
                        f'{side}_rotor_up_n': None if vector is None else -vector[2],
                        f'{side}_rotor_source': rotor.get('source') or rotor['reason'],
                        f'{side}_rotor_configuration_source': rotor.get('configuration_source'),
                        f'{side}_rotor_status': rotor['status'],
                        f'{side}_rotor_reason': rotor['reason'],
                        f'{side}_rotor_calibration': rotor.get('source_status', rotor.get('calibration_status', 'UNAVAILABLE'))})
        rotor_flow = None
        if use_rotor_provider:
            rotor_flow = rotor_flow_provider(state, environment)
            if isinstance(rotor_flow, XV15RotorInputs):
                rotor_flow = transition_rotor_rate_inputs(rotor_flow, state)
        row.update(transition_wing_forces(state, aircraft, environment, polar, rotor_flow=rotor_flow,
                                         illustrative_rotor_flow=demonstration and illustrative_rotor_flow,
                                         body_velocity_mode=body_velocity_mode, takeoff=takeoff,
                                         use_phase1_thrust=demonstration or allow_illustrative_hy or legacy and not prescribed,
                                         pitch_audit=pitch_audit, legacy_level_pitch=legacy_level_pitch,
                                         allow_assumed_hy=allow_assumed_hy, hy_mode=hy_mode,
                                         allow_illustrative_hy=allow_illustrative_hy, hy_reference=hy_reference))
        row.update(transition_state_audit(state, environment, start_audit, time))
        if not use_rotor_provider:
            row['body_rates_status'] = row['body_rate_input_status']
            for axis in 'pqr':
                rate_key = f'body_{axis}'
                row[f'{rate_key}_status'] = row['body_rate_input_status']
                row[f'{rate_key}_source'] = row['body_rate_input_source']
        row.update(transition_airframe_loads(environment, row, polar))
        if nasa and not (demonstration and illustrative_rotor_flow):
            row['lift_n'] = row['wing_freestream_base_lift_n']
            row['drag_n'] = row['wing_freestream_drag_n']
            rotation = transition_body_rotation(state)
            if rotation is not None:
                wing_body = tuple(row[f'wing_freestream_base_force_body_{axis}_n'] for axis in 'xyz')
                wing_forward, _, wing_down = project_known_components(zip(*rotation), wing_body)
                row.update(wing_forward_n=wing_forward, wing_up_n=None if wing_down is None else -wing_down)
            if row['aero_reason'] == '' and None in (row['lift_n'], row['drag_n']):
                row['aero_reason'] = row['wing_wake_reason'] or row['wing_freestream_reason']
        for name in ('cl', 'cd'):
            key = name + '_lookup_reason'
            if row[name] is None and not row.get(key):
                row[key] = row.get('aero_first_blocker') or row['aero_reason']
        transition_body_balance(state, row)
        rotors_known = all(vector is not None for vector in rotor_vectors)
        rotor_forward = sum(vector[0] for vector in rotor_vectors) if rotors_known else None
        rotor_up = -sum(vector[2] for vector in rotor_vectors) if rotors_known else None
        wing_forward, wing_up, weight = row['wing_forward_n'], row['wing_up_n'], row['aircraft_weight_n']
        if nasa:
            body_to_level = transition_body_rotation(state)
            rotor_body = tuple(row[f'total_rotor_body_{axis}_force_n'] for axis in PHASE2_BODY_AXES)
            if body_to_level is None:
                rotor_forward = rotor_up = None
            else:
                rotor_forward, _, rotor_down = project_known_components(zip(*body_to_level), rotor_body)
                rotor_up = None if rotor_down is None else -rotor_down
        net_forward = None if rotor_forward is None or wing_forward is None else rotor_forward + wing_forward
        net_up = None if rotor_up is None or wing_up is None or weight is None else rotor_up + wing_up - weight
        row.update(total_rotor_forward_n=rotor_forward, total_rotor_up_n=rotor_up,
                   net_forward_n=net_forward if demonstration else None, net_up_n=net_up if demonstration else None,
                   planar_subtotal_forward_n=net_forward, planar_subtotal_up_n=net_up,
                   planar_subtotal_status='ILLUSTRATIVE' if demonstration else 'PARTIAL / DIAGNOSTIC ONLY')
        if demonstration:
            row['phase2_force_inputs'] = transition_demo_force_inputs(row, nasa=nasa)
        acceleration = planar_force_balance(mass, row['net_forward_n'], row['net_up_n'])
        row.update(acceleration)
        ax, az = acceleration['forward_acceleration_mps2'], acceleration['vertical_acceleration_mps2']
        balance_reason = ''
        first_force_blocker = ''
        physics_blocker = transition_blocker_audit(row)
        row['first_physics_blocker'] = physics_blocker
        if skip_body_velocity and (nasa or not (prescribed or demonstration)):
            balance_reason = ('' if prescribed else 'Force-based advancement is blocked: ') + BODY_VELOCITY_SKIP_REASON
            first_force_blocker = BODY_VELOCITY_SKIP_REASON
        elif ax is None or az is None:
            missing = [f'{side} {quantity}' for side in ('left', 'right')
                       for quantity, suffix in (('rotor thrust', 'thrust_n'), ('nacelle angle', 'nacelle_deg'))
                       if row[f'{side}_{suffix}'] is None]
            if mass is None:
                missing.append('aircraft mass')
            reasons = [row['aero_reason']] if row['aero_reason'] else []
            if not demonstration and not reasons:
                reasons.append('Complete aircraft forces are unavailable. Phase 2 component loads are diagnostic only.')
            if missing:
                reasons.append('Missing ' + ', '.join(missing))
            balance_reason = '. '.join(reasons) or 'Both net force components and mass are required'
            hy_blocker = (transition_hy_first_blocker(row) if nasa and row.get('pitch_attitude_deg') is not None else '')
            first_force_blocker = physics_blocker
            if (demonstration or legacy) and not row.get('phase2_blocked_calculations'):
                first_force_blocker = next(iter(missing), '') or hy_blocker or row.get('aero_first_blocker') or balance_reason
            if not legacy and not demonstration:
                balance_reason = 'Aircraft motion requires complete translational loads. ' + physics_blocker + '.'
        elif demonstration:
            row['phase2_force_balance_role'] = 'AVAILABLE FOR DEMONSTRATION'
        row.update(force_balance_status='UNAVAILABLE' if balance_reason else 'CALCULATED',
                   force_balance_reason=balance_reason, first_force_blocker=first_force_blocker)
        if hy_mode == 'a31-reference':
            row.update(XV15_TRIM_BENCHMARK['a31_hy_reference'](row, ground_elevation_m=environment.altitude))
        if not prescribed and time == 0:
            row.update(trajectory_status=retained_start, trajectory_source=retained_start)
        if result['force_advanced_axes']:
            row['phase2_motion_mode'] = 'FORCE-BASED / PLANAR DEMONSTRATION'
        result['rows'].append(row)
        result.update(final_state=state, elapsed_s=time)
        if landed:
            result.update(status='GROUND CONTACT', reason='Airborne integration stopped at ground contact')
            break
        if not prescribed and balance_reason:
            result['reason'] = balance_reason
            result['first_blocker'] = first_force_blocker
            break
        if time == duration_s:
            result.update(status='PRESCRIBED' if prescribed else 'CALCULATED', reason='Requested duration reached')
            break

        step += 1
        next_time = min(step * timestep_s, duration_s)
        dt = next_time - time
        if dt <= 0:
            result['reason'] = 'Timestep too small to advance the simulation clock'
            break
        if prescribed:
            state = replace(state, elapsed_s=origin.elapsed_s + next_time,
                            height_agl_m=origin.height_agl_m + origin.vertical_velocity_mps * next_time,
                            forward_distance_m=origin.forward_distance_m + origin.forward_velocity_mps * next_time,
                            lateral_distance_m=origin.lateral_distance_m + origin.lateral_velocity_mps * next_time,
                            body_rates_rad_s=following_rates)
            time = next_time
            row.update(state_update_dt_s=dt, state_update_status='PRESCRIBED CONSTANT VELOCITY')
            continue
        h, vz, vx = state.height_agl_m, state.vertical_velocity_mps, state.forward_velocity_mps
        height = h + vz * dt + .5 * az * dt**2
        # An upward acceleration can bring the aircraft back above ground
        # by the end of the step even if the quadratic reached ground earlier.
        minimum_time = -vz / az if az > 0 and vz < 0 else dt
        minimum_time = min(dt, minimum_time)
        landed = h + vz * minimum_time + .5 * az * minimum_time**2 <= 0
        if landed:
            # Positive ground-intersection time for this constant-acceleration step.
            dt = 2 * h / (math.sqrt(max(0.0, vz**2 - 2 * az * h)) - vz)
            height = 0.0
            next_time = time + dt
        state = replace(state, elapsed_s=origin.elapsed_s + next_time, height_agl_m=height,
                        forward_distance_m=state.forward_distance_m + vx * dt + .5 * ax * dt**2,
                        forward_velocity_mps=vx + ax * dt, vertical_velocity_mps=vz + az * dt,
                        body_rates_rad_s=following_rates)
        result['force_advanced_axes'] = ('forward', 'vertical')
        row.update(phase2_motion_mode='FORCE-BASED / PLANAR DEMONSTRATION', phase2_force_balance_role='MOTION INPUT',
                   force_advanced_axes='forward; vertical',
                   state_update_dt_s=dt, state_update_status='PLANAR CONSTANT-ACCELERATION DEMONSTRATION')
        time = next_time
    return result


def build_animation_trace(environment, takeoff, transition, *, phase1_duration, phase2_duration):
    """Package optional takeoff/conversion samples and existing Phase 2 audit states."""
    conversion = transition.get('conversion') or {}
    frames = [frame.copy() for samples in (takeoff.get('animation_frames', ()),
                                          conversion.get('animation_frames', ())) for frame in samples]
    retained = transition['final_state']
    rows = transition['rows']
    if rows:
        for row in rows:
            attitude = replace(retained, pitch_attitude_deg=row['pitch_attitude_deg'],
                               roll_attitude_deg=row['roll_attitude_deg'])
            frames.append(dict(row, phase='Phase 2', level_to_body=transition_body_rotation(attitude),
                               wing_force_basis=transition.get('animation_wing_force_basis')))
    else:
        preflight = transition['preflight_audit']
        frames.append(dict(
            preflight | animation_state_fields(retained), phase='Phase 2', level_to_body=None,
            wing_force_basis=None, requested_pitch_attitude_deg=preflight.get('pitch_attitude_deg'),
            pitch_attitude_status='UNAVAILABLE', pitch_attitude_reason='Phase 2 start rejected. Phase 1 state retained.',
            requested_heading_deg=preflight.get('heading_deg'), heading_status='PHASE 1 RETAINED STATE',
        ))
    for frame in frames:
        phase = frame['phase']
        if phase == 'Phase 1':
            frame['excluded_loads'] = takeoff['excluded_loads']
        for side, sign in (('left', -1), ('right', 1)):
            nacelle = rotor_input_number(frame.get(f'{side}_nacelle_deg'))
            mast = frame.get(f'{side}_beta_m_deg')
            tilt = frame.get('lateral_mast_tilt_deg')
            if phase == 'Phase 1':
                frame[f'{side}_thrust_body_n'] = rotor_force_body_n(frame[side]['value'], nacelle)
            if phase == 'Conversion':
                mast = None if nacelle is None else 90 - nacelle
                tilt = XV15_LATERAL_MAST_TILT_DEG
            force_axes = None
            if mast is not None and tilt is not None:
                beta, phi = map(math.radians, (mast, tilt))
                u, v, w = xv15_mast_axes_body(sign, math.sin(beta), 0.0 if mast == 90 else math.cos(beta),
                                             math.sin(phi), 0.0 if abs(tilt) == 90 else math.cos(phi))
                force_axes = (tuple(-value for value in u), v, tuple(-value for value in w))
            frame[f'{side}_mast_force_axes_body'] = force_axes
            frame[f'{side}_mast_axis_body'] = (rotor_force_body_n(1.0, nacelle)
                                               if force_axes is None else force_axes[2])
    wind_speed = rotor_input_number(environment.windspeed)
    wind_from = rotor_input_number(environment.winddirection)
    wind = (wind_velocity_ned(wind_speed, wind_from) if None not in (wind_speed, wind_from) and wind_speed >= 0
            else None)
    return dict(
        frames=tuple(frames),
        phase_durations={'Phase 1': phase1_duration, 'Conversion': conversion.get('requested_s'),
                         'Phase 2': phase2_duration},
        phase_elapsed={'Phase 1': takeoff['elapsed_s'], 'Conversion': conversion.get('elapsed_s', 0.0),
                       'Phase 2': transition['elapsed_s']},
        wind_speed_mps=wind_speed, wind_from_deg=wind_from, wind_velocity_ned_mps=wind,
        transition_status=transition['status'], transition_reason=transition['reason'],
    )


def report_transition_equations(simplified=False, nasa=False, prescribed=False, *, staged_conversion=False,
                                body_velocity_mode='calculate'):
    print('Heading-level velocities point forward, right and up. Body axes point forward, right and down.')
    print('Nacelles ramp independently from their starting angles, with 0 deg forward and 90 deg up.')
    if staged_conversion:
        print('Phase 2 starts at the conversion targets and holds those angles.')
    print('Held Phase 1 thrust is a separate diagnostic and can drive the opt-in planar fixture.')
    if body_velocity_mode != 'skip':
        print('Body airflow rotates V_ground - V_wind by the selected attitude.')
    if simplified:
        print('Constant CL and CD give wing forward force −D and upward force L.')
    else:
        if nasa and body_velocity_mode != 'skip':
            print('Fuselage angle of attack α_F = atan2(W, U).')
            print('Wing freestream dynamic pressure q_WFS = 0.5 ρ (U² + W²).')
            print('NASA mast angle βₘ = 90° − nacelle angle.')
            print('CR-166536 A-18–A-20 project hub airflow into mast axes; transpose the rotation for mast loads.')
            print('CG force moments use r × F with matched hub arms.')
            print('Rotor advance ratio μ = hypot(U_HM, V_HM) / (Ω′R).')
            print('CR-166536 A-38 uses the resultant of T, H and Y for each rotor force coefficient.')
            print('CR-166536 p. 25 and A-70 use mean μ and both C_RF values to correct wing AoA.')
            print('CL/CD lookup requires AoA, flap and Mach coverage at each required mast endpoint.')
        elif not nasa:
            print('gamma = atan2(V_air_up, V_air_forward).')
            print('User polar wing AoA approximation = pitch + incidence - gamma; level attitude if pitch is absent.')
    if prescribed:
        print('Prescribed position = starting position + user-supplied velocity × Phase 2 time.')
    else:
        print('The force-based fixture uses a = F_net/m, v_next = v + a*dt and position_next = position + v*dt + 0.5*a*dt².')


AIRCRAFT_TRANSITION_BLOCKER = (
    'Missing installed per-rotor thrust and shaft-power maps across nacelle angle, inflow/airspeed, '
    'RPM or tip Mach, density and blade collective, plus rotor-wake effects on wing-pylon forces.'
)


def report_cell(value):
    return '' if value is None else format(value, '.4g')


def print_report_table(headers, rows):
    table = (headers, *rows)
    widths = [max(map(len, column)) for column in zip(*table)]
    for row in table:
        print('  '.join(cell.rjust(width) for cell, width in zip(row, widths)).rstrip())


def report_blocker_items(details):
    return [item.strip() for item in details.replace(' | ', '; ').split('; ') if item.strip()]


def print_report_bullets(items, indent='  '):
    for item in items:
        print(f'{indent}• {item}')


def transition_checkpoints(rows):
    if not rows:
        return []
    last_time = rows[-1]['phase2_time_s']
    indices = [0, *(min(range(len(rows)), key=lambda i: abs(rows[i]['phase2_time_s'] - target))
                    for target in checkpoint_targets(last_time)), len(rows) - 1]
    return [rows[i] for i in sorted(set(indices))]


def compact_aero_reason(row):
    details = row.get('wing_alpha_missing_inputs')
    if not details or row['aero_reason'] == BODY_VELOCITY_SKIP_REASON:
        return row['aero_reason']
    pitch_reason = row.get('pitch_attitude_reason')
    if pitch_reason and pitch_reason != PHASE2_MISSING_PITCH:
        return 'NASA-corrected wing AoA requires pitch. ' + pitch_reason
    missing = [label for key, label in (
        ('pitch_attitude_status', 'prescribed pitch (--transition-pitch-deg)'),
        ('beta_m_status', 'a common mast angle'),
        ('gamma_status', 'a flight-path angle'),
    ) if row.get(key) == 'UNAVAILABLE']
    if missing:
        return 'NASA-corrected wing AoA requires ' + ', '.join(missing)
    return 'NASA-corrected wing AoA requires ' + details


def report_nacelle_conversion(conversion, total_end_s):
    print('\nNACELLE CONVERSION — PRESCRIBED SCHEDULE')
    print(CONVERSION_STATE_ASSUMPTION)
    if conversion['checkpoints']:
        duration = conversion['elapsed_s']
        start, end = conversion['checkpoints'][0], conversion['checkpoints'][-1]
        angle_keys = ('left_nacelle_deg', 'right_nacelle_deg')
        start_angles = tuple(start[key] for key in angle_keys)
        end_angles = tuple(end[key] for key in angle_keys)
        midpoint = duration / 2
        middle_angles = nacelle_angles_at_time(start_angles, end_angles, midpoint, duration)
        print(f'Total run time — {total_end_s - duration:.6g} to {total_end_s:.6g} s')
        samples = ((0, *start_angles), (midpoint, *middle_angles), (duration, *end_angles))
        print_report_table(('Conversion time (s)', 'Nac L (deg)', 'Nac R (deg)'),
                           [tuple(map(report_cell, row)) for row in samples])


def report_hy_blockers(row):
    blocker = transition_hy_first_blocker(row)
    if blocker:
        print('Rotor H/Y force blockers')
        print_report_bullets(('First H/Y blocker — ' + blocker.replace('lambda_i', 'λᵢ'),))


def report_hy_reference(transition, row):
    source = row.get('phase2_hy_reference_source')
    if not source:
        if transition.get('hy_mode') == 'equation' and row.get('blocker_in_plane_forces'):
            print('H/Y input file — none supplied. Supply condition-matched inputs with --phase2-hy-inputs FILE.')
        return
    print(f'H/Y reference input — {source}')
    previous_status = None
    for point in transition['rows'] or (row,):
        status = point['phase2_hy_reference_status']
        if status == previous_status:
            continue
        previous_status = status
        time = point['phase2_time_s']
        time_label = '' if time is None else f' at Phase 2 t = {time:g} s'
        print(f'  {status}{time_label}')
        for side in ('left', 'right'):
            key = f'{side}_in_plane_h_lambda_coefficient'
            if point.get(key) is not None:
                print(f"    • {side.title()} C₁R/L — {point[key]:.6g} | {point[f'{key}_status']}")
        reason = point['phase2_hy_reference_reason']
        if status == 'MATCHED / ASSUMED INPUTS APPLIED':
            for side in ('left', 'right'):
                for axis in ('h', 'y'):
                    key = f'{side}_rotor_{axis}'
                    if point.get(f'{key}_n') is not None:
                        print(f"    • {side.title()} {axis.upper()} — {point[f'{key}_n']:.6g} N | {point[f'{key}_status']}")
        else:
            print_report_bullets(report_blocker_items(reason), indent='    ')


def report_phase2_missing_data(result, row):
    print('\nPHYSICS DATA STILL MISSING')
    downstream = row.get('phase2_blocked_calculations')
    if downstream:
        if result['status'] != 'UNAVAILABLE':
            print(f"First active blocker — {row['first_physics_blocker']}")
        print(f'Blocked calculations — {downstream}.')
        if row['pitch_attitude_reason'] == NASA_TRIM_VERTICAL_REASON and not result['rows']:
            print('Enter a forward, level Phase 2 state or select another pitch mode.')
            print('Start overrides: --transition-start-height-m METERS --transition-start-velocity FORWARD:RIGHT:UP.')
        return
    if result['status'] != 'UNAVAILABLE':
        print(f"First active blocker — {row['first_physics_blocker']}")
    if row.get('blocker_hub_airflow'):
        print('Blocked calculations — dependent rotor inflow, H/Y and wing AoA.')
    elif transition_hy_first_blocker(row):
        report_hy_blockers(row)
        if row.get('wing_alpha_deg') is None and row.get('aero_selected_model') == 'nasa':
            print('Blocked calculations — complete rotor loads and rotor-corrected wing AoA and CL/CD.')
    print('Complete aircraft response requires installed forces, moments, inertia and control histories.')


def report_phase2_pitch(row):
    pitch = row['pitch_attitude_deg']
    precision = '.1f' if row['pitch_mode'] == PITCH_MODES['nasa-trim'] else '.4g'
    value = '—' if pitch is None else f'{pitch:{precision}}°'
    print(f"Phase 2 pitch mode — {row['pitch_mode']} | {row['pitch_mode_source']}")
    print(f"  Pitch {value} | {row['pitch_attitude_status']} | {row['pitch_attitude_source']}")
    if row['pitch_attitude_reason']:
        print('  ' + row['pitch_attitude_reason'])
    if row.get('pitch_trim_conditions'):
        print('  Chart conditions — ' + row['pitch_trim_conditions'])
        speed, angle = row['pitch_trim_airspeed_kt'], row['pitch_trim_nacelle_deg']
        if speed is not None and angle is not None:
            print(f'  Chart inputs — {speed:.4g} kt forward airspeed, {angle:g}° nacelle')
            print('  Chart reading — ' + row['pitch_trim_uncertainty'])
        elif row['pitch_trim_rejected_speed_kt'] is not None:
            print(f"  {row['pitch_trim_rejected_speed_kt']:.4g} kt (speed magnitude, rejected for trim lookup)")
    if row.get('phase2_load_attitude_basis'):
        print(f"  Pitch-dependent loads — {row['phase2_load_attitude_basis']}")


def report_timed_transition(result, audit_path=None, *, verbose=False, show_pitch=True):
    conversion = result.get('conversion')
    rows = result['rows']
    checkpoints = transition_checkpoints(rows)
    audit = rows[-1] if rows else result['preflight_audit']
    if conversion is None:
        print('\nPHASE 2 — TIMED TRANSITION')
    else:
        report_nacelle_conversion(conversion, (rows[0] if rows else audit)['simulation_time_s'])
        print('\nPHASE 2 — FORWARD FLIGHT')
    mode = {'PRESCRIBED KINEMATIC': 'PRESCRIBED', 'ILLUSTRATIVE PLANAR FORCE DEMONSTRATION': 'ILLUSTRATIVE',
            'STRICT PHYSICS': 'STRICT'}[audit['phase2_requested_mode']]
    elapsed = result['elapsed_s']
    status = result['status']
    outcome = {'PRESCRIBED': 'COMPLETED', 'CALCULATED': 'COMPLETED', 'GROUND CONTACT': 'STOPPED AT GROUND CONTACT',
               'UNAVAILABLE': 'STOPPED EARLY' if elapsed > 0 else 'BLOCKED'}[status]
    print('\nRUN STATUS')
    print(f'Phase 2 — {mode} / {outcome}')
    if audit.get('phase2_mode_source'):
        print(f"Mode selection — {audit['phase2_mode_source']}")
    if show_pitch:
        report_phase2_pitch(audit)
    if rows and audit['pitch_mode'] == PITCH_MODES['nasa-trim'] and audit['pitch_attitude_deg'] is not None:
        first_gap = next((row for row in rows if row['pitch_attitude_deg'] is None), None)
        if first_gap is not None:
            print(f"  Pitch unavailable at t = {first_gap['phase2_time_s']:g} s — {first_gap['pitch_attitude_reason']}")
    if conversion is None:
        print('Conversion — scheduled within the forward-flight clock.')
    else:
        print(f"Conversion elapsed — {conversion['elapsed_s']:.6g} / {conversion['requested_s']:.6g} s "
              f"({conversion['status']})")
    print(f"Forward-flight elapsed — {elapsed:.6g} / {result['requested_s']:.6g} s")
    if rows:
        first = rows[0]
        velocity = ':'.join(f"{first[key]:.4g}" for key in (
            'forward_velocity_mps', 'lateral_velocity_mps', 'vertical_velocity_mps'))
        height_source = first['phase2_start_height_source']
        velocity_source = first['phase2_start_velocity_source']
        test_state = (height_source == velocity_source == 'USER-PRESCRIBED'
                      and first['pitch_attitude_status'] == FIXED_TEST_PITCH_STATUS)
        label = 'Phase 2 start — PRESCRIBED TEST STATE / UNVALIDATED' if test_state else 'Phase 2 start'
        print(f"{label} — {first['height_agl_m']:.4g} m AGL ({height_source}), "
              f'{velocity} m/s ground velocity forward:right:up ({velocity_source})')
    blocker = result['first_blocker'] or result['reason']
    if mode != 'STRICT' and status == 'UNAVAILABLE':
        if rows and rows[-1]['aero_reason']:
            blocker = blocker.replace(rows[-1]['aero_reason'], compact_aero_reason(rows[-1]), 1)
        print('Run stopped')
        print_report_bullets(report_blocker_items(blocker))

    print('\nWHAT ADVANCED')
    if result['prescribed'] and elapsed > 0:
        print('Axes advanced — forward, right and up (position)')
        print('Force model — none for motion. Position follows prescribed constant velocity.')
    elif result['force_advanced_axes']:
        axes = ('vertical (up)' if axis == 'vertical' else axis for axis in result['force_advanced_axes'])
        print('Axes advanced — ' + ' and '.join(axes))
        print('Force model — ' + result['force_model'])
    else:
        print('Axes advanced — none')
        print('Force model — none for motion.' + (' Component loads are diagnostic.' if rows else ''))
    if conversion and conversion['status'] == 'COMPLETED':
        print('Nacelles — prescribed angles during conversion, then held at the targets.')
    elif conversion is None and elapsed > 0:
        print('Nacelles — prescribed angles during forward flight.')

    if mode == 'STRICT' and outcome != 'COMPLETED':
        print('\nSTRICT-MODE GATE')
        blockers = report_blocker_items(blocker)
        if audit['body_velocity_mode'] == 'SKIP':
            print('Force-based advancement is blocked')
            blockers = [BODY_VELOCITY_SKIP_REASON, *(item for item in blockers if item != BODY_VELOCITY_SKIP_REASON)]
        print_report_bullets(blockers)
    report_phase2_missing_data(result, audit)
    if verbose:
        report_phase2_details(result, audit)
    if checkpoints:
        print('\nPHASE 2 CHECKPOINTS')
        print('Start, every 2.5 s, and end, using nearest evaluated timesteps.')
        columns = (('Flight time (s)', 'phase2_time_s'), ('Total run (s)', 'simulation_time_s'),
                   ('Nac L (deg)', 'left_nacelle_deg'),
                   ('Nac R (deg)', 'right_nacelle_deg'), ('AGL (m)', 'height_agl_m'),
                   ('Pitch (deg)', 'pitch_attitude_deg'),
                   ('Fwd (m/s)', 'forward_velocity_mps'), ('Up (m/s)', 'vertical_velocity_mps'),
                   ('Lift (N)', 'lift_n'), ('Drag (N)', 'drag_n'), ('Net up (N)', 'net_up_n'))
        print_report_table([label for label, _ in columns],
                           [tuple(report_cell(row.get(key)) for _, key in columns) for row in checkpoints])
        if verbose:
            report_transition_checkpoint_details(checkpoints)
    else:
        print('Phase 2 checkpoints — NOT EVALUATED')
    print('\nCSV OUTPUTS')
    report_transition_csvs(result, checkpoints, audit_path)


def report_phase2_details(result, audit):
    rows = result['rows']
    if rows and audit.get('phase2_force_inputs'):
        left = report_cell(audit['phase1_handoff_left_nacelle_deg']) or 'unavailable'
        right = report_cell(audit['phase1_handoff_right_nacelle_deg']) or 'unavailable'
        print(f"Phase 1 handoff — {audit['phase1_handoff_status']} | {audit['phase1_handoff_model_status']} | "
              f"{audit['phase1_handoff_height_agl_m']:.4g} m AGL, {audit['phase1_handoff_up_mps']:.4g} m/s up | "
              f"Nacelles L/R {left}/{right} deg")
    if rows:
        first = rows[0]
        pitch = first['pitch_attitude_deg']
        left = report_cell(first['left_nacelle_deg']) or 'unavailable'
        right = report_cell(first['right_nacelle_deg']) or 'unavailable'
        print(f"Start {first['height_agl_m']:.4g} m AGL ({first['phase2_start_height_source']}) | "
              f"Velocity {first['forward_velocity_mps']:.4g} m/s forward, {first['lateral_velocity_mps']:.4g} m/s right, "
              f"{first['vertical_velocity_mps']:.4g} m/s up "
              f"({first['phase2_start_velocity_source']})")
        pitch_display = 'UNAVAILABLE' if pitch is None else f"{pitch:.4g}° ({first['pitch_attitude_status']})"
        print(f"Start nacelles L/R {left}/{right} deg ({first['phase2_start_nacelle_source']}) | Pitch {pitch_display}")
    print('\nAIRCRAFT LOAD AVAILABILITY')
    axes = [(f'Body {axis}', f'total_body_f{letter}_n', 'N') for axis, letter in zip(PHASE2_BODY_AXES, 'xyz')]
    axes += [(f'CG {axis}', f'total_body_{axis}_moment_nm', 'N·m') for axis in PHASE2_MOMENT_AXES]
    print_report_table(('Axis', 'Status', 'Value', 'Unit'), [
        (axis, audit.get(f'{key}_status', 'UNAVAILABLE'), report_cell(audit.get(key)), unit)
        for axis, key, unit in axes])
    unavailable_loads = {}
    for axis, key, _ in axes:
        if audit.get(key) is None:
            reason = audit.get(f'{key}_reason') or result['first_blocker'] or result['reason']
            unavailable_loads.setdefault(reason, []).append(axis)
    for reason, labels in unavailable_loads.items():
        print('  ' + ', '.join(labels))
        print_report_bullets(report_blocker_items(reason), indent='    ')
    print(f"Phase 2 assumptions — {audit['phase2_assumptions']}")
    if rows and audit.get('phase2_force_inputs'):
        print('\nFORCE DEMONSTRATION LOADS AT LAST EVALUATION')
        print_report_bullets(audit['phase2_force_inputs'].split(' | '))


def report_transition_checkpoint_details(checkpoints):
    print('Forward and upward values are positive in their named directions.')

    def number(value):
        if value is None or value == '':
            return ''
        if value == 0:
            return '0'
        text = format(value, '.3g')
        if value and 0.001 <= abs(value) < 1e6 and 'e' in text:
            text = format(float(text), f'.{max(0, 2 - math.floor(math.log10(abs(value))))}f')
        return text

    asymmetric = any(row['left_nacelle_deg'] != row['right_nacelle_deg'] for row in checkpoints)

    def angle(row):
        left = number(row['left_nacelle_deg'])
        return left + '/' + number(row['right_nacelle_deg']) if asymmetric else left

    def table(title, columns):
        print('\n' + title)
        values = [[getter(row) for _, getter in columns] for row in checkpoints]
        widths = [max(len(label), *(len(row[i]) for row in values))
                  for i, (label, _) in enumerate(columns)]
        print('  '.join(label.rjust(width) for (label, _), width in zip(columns, widths)))
        print('  '.join('—' * width for width in widths))
        for row in values:
            print('  '.join(value.rjust(width) for value, width in zip(row, widths)))

    def field(key):
        return lambda row: number(row.get(key))

    table('TRANSITION CHECKPOINTS', (
        ('t (s)', field('phase2_time_s')),
        ('Tilt L/R (deg)' if asymmetric else 'Tilt (deg)', angle),
        ('AGL (m)', field('height_agl_m')),
        ('Fwd (m/s)', field('forward_velocity_mps')),
        ('Up (m/s)', field('vertical_velocity_mps')),
        ('Air (m/s)', field('airspeed_mps')),
    ))
    table('FORCE CHECKPOINTS — upward positive', (
        ('t (s)', field('phase2_time_s')),
        ('Rotor up (N)', field('total_rotor_up_n')),
        ('Lift (N)', field('lift_n')),
        ('Net up (N)', field('net_up_n')),
        ('a up (m/s²)', field('vertical_acceleration_mps2')),
    ))
    nasa = 'wing_pylon_lookup_status' in checkpoints[0]
    aoa_columns = (
        ('t (s)', field('phase2_time_s')),
        ('Air fwd (m/s)', field('air_forward_mps')),
        ('Air up (m/s)', field('air_up_mps')),
        ('Pitch (deg)', field('pitch_attitude_deg')),
        ('Gamma (deg)', field('gamma_deg')),
        ('Fuselage AoA (deg)', field('fuselage_alpha_deg')),
    )
    if nasa:
        aoa_columns += (('Rotor correction (deg)', field('rotor_flow_correction_deg')),)
    table('ANGLE OF ATTACK CHECKPOINTS', aoa_columns + (('Wing AoA (deg)', field('wing_alpha_deg')),))
    if nasa:
        table('ROTOR-FLOW CHECKPOINTS', (
            ('t (s)', field('phase2_time_s')),
            ('μL', field('mu_left')),
            ('μR', field('mu_right')),
            ('Mean μ', field('rotor_advance_ratio_mean')),
            ('Floored μ', field('rotor_advance_ratio_for_correction')),
            ('CRFL', field('c_rf_left')),
            ('CRFR', field('c_rf_right')),
        ))
    lookup_columns = (
        ('t (s)', field('phase2_time_s')),
        ('Tilt L/R (deg)' if asymmetric else 'Tilt (deg)', angle),
    )
    if nasa:
        first = checkpoints[0]
        print(f'NASA flap/flaperon setting: {first["flap_deg"]:g}°/{first["flaperon_deg"]:g}° throughout Phase 2.')
        lookup_columns += (('Requested mast (deg)', field('beta_m_deg')),
                           ('Table mast (deg)', field('table_mast_deg')), ('Mach', field('mach')))
    table('WING-PYLON DRAG CHECKPOINTS' if nasa else 'WING DRAG CHECKPOINTS', lookup_columns + (
        ('CL', field('cl')),
        ('CD', field('cd')),
        ('q (Pa)', field('q_pa')),
        ('S (m²)', field('aero_reference_area_m2')),
        ('Drag (N)', field('drag_n')),
    ))
    for status in dict.fromkeys(row['pitch_attitude_status'] for row in checkpoints):
        print('Phase 2 pitch attitude: ' + status + (' for the AoA calculation' if status == 'USER-PRESCRIBED' else ''))
    for status in dict.fromkeys(row['wing_alpha_status'] for row in checkpoints):
        print('Wing AoA status: ' + status)
    for source in dict.fromkeys(row['wing_alpha_source'] for row in checkpoints if row['wing_alpha_source']):
        print('Wing AoA method: ' + source)
    if nasa:
        for key, label in (
            ('rotor_flow_status', 'Rotor inputs for the NASA wing AoA correction'),
            ('rotor_flow_correction_status', 'Rotor-flow correction'),
            ('rotor_flow_input_note', 'Rotor input note'),
            ('wing_pylon_lookup_status', 'Wing-pylon coefficient lookup'),
        ):
            for value in dict.fromkeys(row.get(key) for row in checkpoints if row.get(key)):
                print(f'{label}: {value}')
    if nasa:
        print('The NASA p. 25 correction applies to freestream AoA. Wake-immersed wing loads are outside this model.')
    print('Tilt is the nacelle direction. L/R shows both sides when they differ.')
    print('Lift is wing lift magnitude; net upward force uses the modeled vertical components.')
    for status in dict.fromkeys(row['aero_status'] for row in checkpoints):
        print('Wing model status: ' + status)


def report_rotor_flow_inputs(row):
    """Report the last evaluated rotor-flow inputs and their provenance."""
    if 'body_rates_status' not in row:
        if row.get('rotor_flow_assumptions'):
            print('Rotor-flow assumptions — ' + row['rotor_flow_assumptions'])
        return
    print(f'\nROTOR-FLOW INPUTS AT t = {row["phase2_time_s"]:g} s')

    def show(label, key, unit, places=3, *, status_key=None, source_key=None):
        raw = row.get(key)
        value = '—'
        if raw is not None:
            value = f'{raw:.6g} {unit}' if unit == 'dimensionless' else format_quantity(raw, unit, places=places)
        status = row[status_key or key + '_status']
        source = row[source_key or key + '_source']
        print(f'  {label}  {value} | {status} | {source}')

    show('Heading', 'heading_deg', 'deg true', status_key='heading_status', source_key='heading_source')
    for name in ('u', 'v', 'w'):
        show(f'Body {name.upper()}', f'body_{name}_mps', 'm/s',
             status_key=f'body_{name}_status', source_key=f'body_{name}_source')
    for name in ('p', 'q', 'r'):
        show(f'Body {name}', f'body_{name}_rad_s', 'rad/s',
             status_key=f'body_{name}_status', source_key=f'body_{name}_source')
    show('Rotor radius', 'rotor_radius_m', 'm', status_key='rotor_radius_status',
         source_key='rotor_geometry_source')
    show('Blade count per rotor', 'rotor_blade_count', 'blades', places=0)
    show('Blade chord', 'rotor_blade_chord_m', 'm', places=4, status_key='rotor_blade_chord_status',
         source_key='rotor_blade_chord_source')
    show('Geometric solidity σ', 'rotor_solidity', 'dimensionless')
    show('Pitch-flap coupling δ3', 'rotor_delta3_deg', 'deg', status_key='rotor_delta3_status',
         source_key='rotor_delta3_source')
    show('Lateral mast tilt', 'lateral_mast_tilt_deg', 'deg', status_key='lateral_mast_tilt_status',
         source_key='lateral_mast_tilt_source')
    geometry = f'  CG-to-hub geometry | {row["hub_geometry_status"]}'
    if row['hub_geometry_source']:
        geometry += f' | {row["hub_geometry_source"]}'
    print(geometry)
    if row['hub_geometry_note']:
        print('  ' + row['hub_geometry_note'])
    if row['hub_geometry_xml_fields_inspected']:
        print('  XML fields inspected — ' + row['hub_geometry_xml_fields_inspected'])
    for side in ('left', 'right'):
        offset = tuple(row[f'{side}_cg_to_hub_{axis}_m'] for axis in ('x', 'y', 'z'))
        if None not in offset:
            print(f'  {side.title()} CG-to-hub (forward/right/down)  {format_vector(offset, "m")}'
                  f' | {row[f"{side}_cg_to_hub_status"]} | {row[f"{side}_cg_to_hub_source"]}')
        show(f'{side.title()} mast angle β', f'{side}_beta_m_deg', 'deg',
             status_key=f'{side}_beta_m_status', source_key=f'{side}_beta_m_source')
        show(f'{side.title()} rotor speed', f'{side}_rotor_rpm', 'rpm', places=0)
        show(f'{side.title()} shaft Ω', f'{side}_rotor_omega_rad_s', 'rad/s', places=4,
             status_key=f'{side}_rotor_omega_status', source_key=f'{side}_rotor_omega_source')
        show(f'{side.title()} effective Ω′', f'{side}_rotor_omega_effective_rad_s', 'rad/s', places=4,
             status_key=f'{side}_rotor_speed_status', source_key=f'{side}_rotor_omega_effective_source')
        for frame, status_key in (('body', 'hub_velocity_body'), ('mast', 'hub_velocity')):
            values = tuple(row[f'{side}_hub_{axis}_{frame}_mps'] for axis in ('u', 'v', 'w'))
            velocity = '—' if None in values else format_vector(values, 'm/s')
            print(f'  {side.title()} hub U/V/W ({frame})  {velocity} | {row[f"{side}_{status_key}_status"]}'
                  f' | {row[f"{side}_{status_key}_source"]}')
        show(f'{side.title()} wind azimuth ξ', f'{side}_wind_azimuth_rad', 'rad',
             status_key=f'{side}_wind_azimuth_status', source_key=f'{side}_wind_azimuth_source')
        if row[f'{side}_wind_azimuth_reason']:
            print('    ' + row[f'{side}_wind_azimuth_reason'])
        show(f'{side.title()} axial hub inflow λ₀', f'{side}_in_plane_lambda_zero', 'dimensionless',
             status_key=f'{side}_in_plane_lambda_zero_status', source_key=f'{side}_in_plane_lambda_zero_source')
        for name in ('h', 'y'):
            key = f'{side}_rotor_{name}_bar_n'
            show(f'{side.title()} wind-mast {name.upper()}-bar', key, 'N',
                 status_key=f'{key}_status', source_key=f'{key}_source')
        for name in ('t', 'h', 'y'):
            show(f'{side.title()} mast {name.upper()}', f'{side}_rotor_{name}_n', 'N',
                 status_key=f'{side}_rotor_{name}_status', source_key=f'{side}_rotor_{name}_source')
        show(f'{side.title()} μ', f'mu_{side}', 'dimensionless',
             status_key=f'{side}_advance_ratio_status', source_key=f'{side}_advance_ratio_source')
        show(f'{side.title()} C_RF', f'c_rf_{side}', 'dimensionless',
             status_key=f'{side}_force_coefficient_status', source_key=f'{side}_force_coefficient_source')
        if row[f'{side}_in_plane_state_assumptions']:
            print(f'  {side.title()} operating inputs — {row[f"{side}_in_plane_state_assumptions"]}')
    # Raw external providers can document assumptions beyond the built-in ones shown above.
    if row.get('rotor_flow_assumptions') and row['body_rates_status'] != 'ASSUMED':
        print('Rotor-flow assumptions — ' + row['rotor_flow_assumptions'])


def report_inputs_and_assumptions(transition):
    print('\nINPUTS AND ASSUMPTIONS')
    row = transition['rows'][-1] if transition['rows'] else transition['preflight_audit']
    for field, key, value_key, unit in (
        ('Air density', 'air_density', 'air_density_kg_m3', 'kg/m³'),
        ('Wind speed', 'wind_speed', 'wind_speed_mps', 'm/s'),
        ('Wind FROM', 'wind_from', 'wind_from_deg', 'deg true'),
        ('Temperature', 'temperature', 'temperature_c', '°C'),
    ):
        value = format_quantity(row[value_key], unit, places=3)
        print(f'  {field}  {value} | {row[f"{key}_status"]} | {row[f"{key}_source"]}')
    for key, label, value in (
        ('rotor_model', 'Rotor model', row['rotor_model']),
        ('timestep', 'Integration timestep', f'{row["timestep_s"]:g} s' if 'timestep_s' in row else None),
        ('transition_end', 'Nacelle targets L/R', row.get('transition_end_deg')),
        ('transition_flaps', 'Wing flap/flaperon', row.get('transition_flaps_deg')),
        ('collective_config', 'Collective configuration', row.get('left_rotor_configuration_source')),
    ):
        if row.get(f'{key}_status') == 'DEFAULTED' and value is not None:
            print(f'  {label}  {value} | DEFAULTED | {row[f"{key}_source"]}')
    for side in ('left', 'right'):
        ct = row[f'{side}_thrust_coefficient']
        value = '—' if ct is None else format(ct, '.6g')
        print(f'  {side.title()} selected C_T  {value} | {row[f"{side}_ct_status"]}'
              f' | {row[f"{side}_ct_data_kind"]} | {row[f"{side}_ct_source"] or row[f"{side}_ct_reason"]}')
        if ct is None and row[f'{side}_ct_source']:
            print('    ' + row[f'{side}_ct_reason'])
        lower = row[f'{side}_ct_pitch_min_deg']
        if lower is not None:
            print(f'    Model bounds {lower:g} to {row[f"{side}_ct_pitch_max_deg"]:g} deg'
                  f' | {row[f"{side}_ct_pitch_bounds_basis"]} | {row[f"{side}_ct_pitch_bounds_source"]}')
    print('  Selected C_T application — ' + row['selected_ct_application'])
    print(f'  CR-177436 hover C_T | {row["cr177436_hover_ct_status"]} | {row["cr177436_hover_ct_source"]}')
    print('  ' + row['cr177436_hover_ct_coverage'])
    print('  ' + row['cr177436_hover_ct_limitation'])
    print('  ' + row['cr177436_hover_ct_data_kind'])
    if transition['rows']:
        report_rotor_flow_inputs(row)
        if row.get('rotor_flow_missing_inputs'):
            print('  Unavailable rotor inputs or results')
            print_report_bullets(row['rotor_flow_missing_inputs'].split(', '), indent='    ')
    else:
        print(f'  Heading  {row["heading_deg"]:g} deg true | {row.get("heading_status", "PRESCRIBED")}'
              f' | {row.get("heading_source", "TMPE Phase 2 fixed heading")}')
        speed = format_quantity(row['left_rotor_rpm'], 'rpm', places=0)
        print(f'  Accepted rotor-speed input for both rotors  {speed} | {row["left_rotor_rpm_source"]}')
        print('  Phase 2 rotor flow | NOT EVALUATED | ' + transition['reason'])


def write_transition_audit(rows, audit_path, *, label='Stage 2 audit'):
    # Keep the complete values and time keys for analysis and joins.
    numeric_groups = (
        ('audit_record', 'phase2_time_s', 'simulation_time_s', 'height_agl_m', 'forward_distance_m',
         'lateral_distance_m', 'north_distance_m', 'east_distance_m', 'forward_velocity_mps',
         'lateral_velocity_mps', 'vertical_velocity_mps', 'north_velocity_mps', 'east_velocity_mps',
         'down_velocity_mps', 'mass_kg', 'aircraft_weight_n', 'state_update_dt_s'),
        ('left_nacelle_deg', 'right_nacelle_deg', 'left_thrust_n', 'right_thrust_n',
         'left_collective_input_deg', 'right_collective_input_deg', 'left_thrust_coefficient',
         'right_thrust_coefficient', 'left_cr177436_hover_ct', 'right_cr177436_hover_ct',
         'left_cr177436_hover_thrust_n', 'right_cr177436_hover_thrust_n',
         'left_rotor_forward_n', 'left_rotor_up_n', 'right_rotor_forward_n', 'right_rotor_up_n',
         'total_rotor_forward_n', 'total_rotor_up_n'),
        ('wind_speed_mps', 'wind_from_deg', 'wind_forward_mps', 'wind_east_mps', 'wind_cross_plane_mps', 'wind_down_mps',
         'air_forward_mps', 'air_lateral_mps', 'air_down_mps', 'air_up_mps', 'airspeed_mps', 'air_density_kg_m3', 'temperature_c',
         'air_speed_of_sound_mps', 'rotor_cg_airspeed_mps'),
        ('heading_deg', 'pitch_attitude_deg', 'roll_attitude_deg', 'body_u_mps', 'body_v_mps', 'body_w_mps',
         'body_p_rad_s', 'body_q_rad_s', 'body_r_rad_s',
         'beta_m_deg', 'lateral_mast_tilt_deg', 'lxh_m', 'lyh_m', 'lzh_m', 'rotor_radius_m',
         'rotor_blade_count', 'rotor_blade_chord_m', 'rotor_solidity', 'rotor_delta3_deg', 'rotor_delta3_tan'),
        ('left_beta_m_deg', 'left_cg_to_hub_x_m', 'left_cg_to_hub_y_m', 'left_cg_to_hub_z_m',
         'left_hub_u_body_mps', 'left_hub_v_body_mps', 'left_hub_w_body_mps',
         'left_hub_u_mast_mps', 'left_hub_v_mast_mps', 'left_hub_w_mast_mps',
         'left_rotor_rpm', 'left_rotor_omega_rad_s', 'left_rotor_omega_effective_rad_s',
         'left_rotor_shaft_tip_speed_mps', 'left_in_plane_effective_tip_speed_mps', 'left_rotor_tip_mach',
         'left_rotor_rotational_tip_mach',
         'left_in_plane_dn_n', 'left_in_plane_q6_n', 'left_in_plane_induced_iteration_count',
         'left_wind_azimuth_rad', 'left_wind_mast_p_hat', 'left_wind_mast_q_hat', 'left_in_plane_lambda_zero',
         'left_rotor_h_bar_n', 'left_rotor_y_bar_n', 'left_rotor_t_n', 'left_rotor_h_n', 'left_rotor_y_n', 'c_rf_left', 'mu_left'),
        ('right_beta_m_deg', 'right_cg_to_hub_x_m', 'right_cg_to_hub_y_m', 'right_cg_to_hub_z_m',
         'right_hub_u_body_mps', 'right_hub_v_body_mps', 'right_hub_w_body_mps',
         'right_hub_u_mast_mps', 'right_hub_v_mast_mps', 'right_hub_w_mast_mps',
         'right_rotor_rpm', 'right_rotor_omega_rad_s', 'right_rotor_omega_effective_rad_s',
         'right_rotor_shaft_tip_speed_mps', 'right_in_plane_effective_tip_speed_mps', 'right_rotor_tip_mach',
         'right_rotor_rotational_tip_mach',
         'right_in_plane_dn_n', 'right_in_plane_q6_n', 'right_in_plane_induced_iteration_count',
         'right_wind_azimuth_rad', 'right_wind_mast_p_hat', 'right_wind_mast_q_hat', 'right_in_plane_lambda_zero',
         'right_rotor_h_bar_n', 'right_rotor_y_bar_n', 'right_rotor_t_n', 'right_rotor_h_n', 'right_rotor_y_n', 'c_rf_right', 'mu_right'),
        ('rotor_advance_ratio_mean', 'rotor_advance_ratio_for_correction', 'rotor_wing_induction',
         'wing_area_m2', 'wing_incidence_deg', 'gamma_deg', 'fuselage_alpha_rad', 'fuselage_alpha_deg',
         'rotor_flow_correction_rad', 'rotor_flow_correction_deg',
         'wing_alpha_rad', 'wing_alpha_deg', 'alpha_deg',
         'table_mast_deg',
         'flap_deg', 'flaperon_deg', 'mach', 'q_pa', 'aero_reference_area_m2',
         'cl', 'cd', 'lift_n', 'drag_n', 'wing_forward_n', 'wing_up_n'),
        ('net_forward_n', 'net_up_n', 'forward_acceleration_mps2', 'vertical_acceleration_mps2'),
        ('total_body_fx_n', 'total_body_fy_n', 'total_body_fz_n', 'net_body_fx_n', 'net_body_fy_n',
         'net_body_fz_n', 'total_body_roll_moment_nm', 'total_body_pitch_moment_nm', 'total_body_yaw_moment_nm'),
    )
    fields = list(dict.fromkeys(key for row in rows for key in row))
    ordered = [key for group in numeric_groups for key in group if key in fields]
    # Preserve every status/source/validation field, including future additions.
    fieldnames = ordered + [key for key in fields if key not in ordered]
    output_path = None
    try:
        if audit_path is None:
            output_dir = Path('output')
            output_dir.mkdir(exist_ok=True)
            stream = tempfile.NamedTemporaryFile(mode='w', newline='', encoding='utf-8',
                dir=output_dir, prefix='stage2_audit_', suffix='.csv', delete=False)
        else:
            stream = audit_path.open('x', newline='', encoding='utf-8')
        output_path = Path(stream.name)
        with stream:
            writer = csv.DictWriter(stream, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
        print(f'{label} CSV ({len(rows)} rows): {output_path}')
    except OSError as exc:
        print(f'{label} CSV UNAVAILABLE — {exc.filename or output_path or audit_path or Path("output")}'
              f' — {exc.strerror or type(exc).__name__}')
    return output_path


def write_transition_report(path, fieldnames, rows, *, exact=False):
    try:
        with path.open('x', newline='', encoding='utf-8') as stream:
            writer = csv.DictWriter(stream, fieldnames=fieldnames)
            writer.writeheader()
            for row in rows:
                values = {key: row.get(key) for key in fieldnames}
                # Keep exact time keys so the three reports can be joined on time.
                writer.writerow({key: format(value, '.8g') if not exact and isinstance(value, float) and not key.endswith('_time_s')
                                 else value for key, value in values.items()})
        print(f'Stage 2 report CSV ({len(rows)} rows): {path}')
    except OSError as exc:
        if exact:
            raise
        print(f'Stage 2 report CSV UNAVAILABLE — {path} — {exc.strerror or type(exc).__name__}')


def report_transition_csvs(result, checkpoints, audit_path, *, report_dir=None):
    rows = result['rows']
    in_run_folder = report_dir is not None
    if not in_run_folder and not rows and 'preflight_audit' not in result:
        return
    if not in_run_folder:
        output_path = write_transition_audit(rows or [result['preflight_audit']], audit_path)
        run_path = output_path or audit_path
        report_parent = run_path.parent if run_path is not None else Path('output')
        try:
            if output_path is None:
                # A failed audit open can leave the requested name belonging to an earlier run.
                report_dir = Path(tempfile.mkdtemp(dir=report_parent, prefix='stage2_reports_'))
            else:
                report_dir = output_path.with_name(f'{output_path.stem}_reports')
                report_dir.mkdir()
        except OSError as exc:
            print(f'Stage 2 report CSVs UNAVAILABLE — {exc.filename or report_parent}'
                  f' — {exc.strerror or type(exc).__name__}')
            return

    run_fields = ('run_id', 'sample_index', 'phase', 'phase_time_s', 'simulation_time_s',
                  'scenario_mode', 'physics_mode', 'nacelle_schedule_status', 'requested_phase_start_time_s',
                  'air_density_kg_m3', 'temperature_c', 'wind_speed_mps', 'wind_from_deg',
                  'wind_north_mps', 'wind_east_mps', 'wind_down_mps', 'air_north_mps', 'air_east_mps', 'air_down_mps',
                  'body_u_mps', 'body_v_mps', 'body_w_mps', 'spatial_airspeed_mps',
                  'ground_elevation_msl_m', 'height_agl_m', 'altitude_msl_m',
                  'north_distance_m', 'east_distance_m', 'north_velocity_mps', 'east_velocity_mps',
                  'roll_attitude_deg', 'pitch_attitude_deg', 'heading_deg', 'heading_target_deg', 'mass_kg') if in_run_folder else ()

    def write_report(filename, fields, selected_rows):
        write_transition_report(report_dir / filename, tuple(dict.fromkeys(run_fields + fields)),
                                selected_rows, exact=in_run_folder)

    checkpoint_fields = (
        'audit_record', 'phase2_time_s', 'simulation_time_s', 'height_agl_m', 'forward_distance_m',
        'lateral_distance_m', 'forward_velocity_mps', 'lateral_velocity_mps', 'vertical_velocity_mps',
        'left_nacelle_deg', 'right_nacelle_deg', 'state_update_dt_s', 'state_update_status', 'force_advanced_axes',
        'airspeed_mps', 'left_thrust_n', 'right_thrust_n', 'total_rotor_forward_n', 'total_rotor_up_n',
        'lift_n', 'drag_n',
        'wing_forward_n', 'wing_up_n',
        'aircraft_weight_n', 'net_forward_n', 'net_up_n',
        'forward_acceleration_mps2', 'vertical_acceleration_mps2',
        'phase2_status', 'phase2_reason', 'aero_status', 'aero_reason',
        'trajectory_status', 'trajectory_source', 'phase2_requested_mode', 'phase2_motion_mode',
        'body_velocity_mode', 'body_velocity_mode_source', 'body_velocity_status', 'body_velocity_reason',
        *PHASE2_PITCH_FIELDS, 'pitch_enabled_quantities',
        'phase2_force_balance_role', 'force_balance_status', 'first_force_blocker', 'first_physics_blocker', 'force_balance_reason',
        'phase2_start_height_source', 'phase2_start_velocity_source', 'phase2_start_nacelle_source',
        'phase2_start_acceptance_status', 'phase1_handoff_model_status', 'prescribed_state_axes', 'phase2_assumptions',
        'longitudinal_3dof_status', 'six_dof_status', 'aircraft_transition_status',
        *(f'blocker_{group}' for group, _ in PHASE2_BLOCKER_GROUPS),
        'phase1_axial_projection_role', 'selected_ct_application',
        'left_rotor_calibration', 'right_rotor_calibration', 'left_rotor_source', 'right_rotor_source',
        'cl', 'cd', 'aero_source', 'aero_validation',
    )
    checkpoint_fields += ('phase2_hy_mode',)
    if result.get('hy_mode') == 'a31-reference':
        checkpoint_fields += XV15_TRIM_BENCHMARK['A31_HY_FIELDS']
    if 'conversion' in result:
        checkpoint_fields += (
            'conversion_status', 'conversion_duration_s', 'conversion_elapsed_s', 'conversion_reason',
            'conversion_left_start_deg', 'conversion_right_start_deg',
            'conversion_left_target_deg', 'conversion_right_target_deg',
            'conversion_state_assumption', 'phase2_requested_duration_s',
        )
    companion_rows = []
    for row in rows:
        raw_aero_reason = row.get('aero_reason') or ''
        aero_reason = compact_aero_reason(row) if raw_aero_reason else ''
        if row is rows[-1]:
            status, reason = result['status'], result['reason']
            if aero_reason != raw_aero_reason:
                reason = reason.replace(raw_aero_reason, aero_reason, 1)
        else:
            status = 'PRESCRIBED' if result.get('prescribed') else row.get('force_balance_status', row['trajectory_status'])
            reason = '' if result.get('prescribed') else aero_reason
        balance_reason = row.get('force_balance_reason') or ''
        if raw_aero_reason and aero_reason != raw_aero_reason:
            balance_reason = balance_reason.replace(raw_aero_reason, aero_reason, 1)
        companion_rows.append(dict(row, phase2_status=status, phase2_reason=reason,
                                   aero_reason=aero_reason, force_balance_reason=balance_reason,
                                   requested_mast_deg=row.get('beta_m_deg'),
                                   requested_mast_status=row.get('beta_m_status')))
    checkpoint_times = {row['phase2_time_s'] for row in checkpoints}
    preflight = result.get('preflight_audit')
    if preflight is not None:
        companion_rows.append(dict(preflight, phase2_status=result['status'], phase2_reason=result['reason']))
        checkpoint_times.add(None)
    write_report('stage2_checkpoints.csv', checkpoint_fields,
                 [row for row in companion_rows if row['phase2_time_s'] in checkpoint_times])
    blocker_fields = ('audit_record', 'phase2_time_s', 'phase2_requested_mode', 'first_physics_blocker',
                      'first_force_blocker', 'subsystem', 'missing_inputs')
    blockers = [
        dict({key: row.get(key) for key in (*run_fields, *blocker_fields[:-2])},
             subsystem=label, missing_inputs=row[f'blocker_{group}'])
        for row in companion_rows for group, label in PHASE2_BLOCKER_GROUPS if row.get(f'blocker_{group}')
    ]
    for row in companion_rows:
        if row.get('integrated'):
            for side in ('left', 'right'):
                for axis in 'hy':
                    key = f'{side}_rotor_{axis}'
                    if row.get(f'{key}_n') is None:
                        blockers.append(dict({field: row.get(field) for field in (*run_fields, *blocker_fields[:-2])},
                                             subsystem=f'{side.title()} rotor {axis.upper()}',
                                             missing_inputs=row.get(f'{key}_reason') or 'Component unavailable'))
    write_report('stage2_blockers.csv', blocker_fields, blockers)

    rotor_columns = (
        ('nacelle_deg', 'nacelle_deg'), ('mast_angle_deg', 'beta_m_deg'),
        ('rotor_rpm', 'rotor_rpm'), ('rotor_rpm_status', 'rotor_rpm_status'),
        ('rotor_rpm_source', 'rotor_rpm_source'),
        ('effective_tip_speed_mps', 'in_plane_effective_tip_speed_mps'),
        ('tip_mach', 'rotor_tip_mach'), ('tip_mach_status', 'rotor_tip_mach_status'),
        ('rotational_tip_mach', 'rotor_rotational_tip_mach'),
        ('axial_inflow_ratio', 'in_plane_lambda_zero'), ('wind_azimuth_rad', 'wind_azimuth_rad'),
        ('axial_inflow_ratio_status', 'in_plane_lambda_zero_status'), ('axial_inflow_ratio_source', 'in_plane_lambda_zero_source'),
        ('axial_inflow_ratio_reason', 'in_plane_lambda_zero_reason'), ('wind_azimuth_status', 'wind_azimuth_status'),
        ('wind_azimuth_source', 'wind_azimuth_source'), ('wind_azimuth_reason', 'wind_azimuth_reason'),
        ('total_inflow_ratio', 'in_plane_total_inflow'), ('cdf', 'in_plane_profile_drag_factor'),
        ('cr166536_ct', 'in_plane_cr166536_ct'), ('cr166536_ct_over_sigma', 'in_plane_cr166536_ct_over_sigma'),
        ('hub_u_body_mps', 'hub_u_body_mps'), ('hub_v_body_mps', 'hub_v_body_mps'), ('hub_w_body_mps', 'hub_w_body_mps'),
        ('hub_u_mast_mps', 'hub_u_mast_mps'), ('hub_v_mast_mps', 'hub_v_mast_mps'), ('hub_w_mast_mps', 'hub_w_mast_mps'),
        ('hub_velocity_status', 'hub_velocity_status'), ('hub_velocity_source', 'hub_velocity_source'),
        *((f'cg_external_{quantity}{suffix}', f'cg_external_{quantity}{suffix}')
          for quantity in ('u_mast_mps', 'v_mast_mps', 'w_mast_mps', 'mu_shaft', 'lambda_zero_shaft', 'xi_rad')
          for suffix in ('', '_status', '_source', '_reason')),
        ('cg_to_hub_x_m', 'cg_to_hub_x_m'), ('cg_to_hub_y_m', 'cg_to_hub_y_m'), ('cg_to_hub_z_m', 'cg_to_hub_z_m'),
        ('cg_to_hub_status', 'cg_to_hub_status'), ('cg_to_hub_source', 'cg_to_hub_source'),
        ('dn_n', 'in_plane_dn_n'), ('q6_n', 'in_plane_q6_n'),
        ('induced_inflow_ratio', 'in_plane_induced_inflow'),
        ('induced_velocity_mps', 'in_plane_induced_velocity_mps'),
        ('induced_inflow_iterations', 'in_plane_induced_iteration_count'),
        ('induced_inflow_status', 'in_plane_induced_convergence_status'),
        ('induced_inflow_reason', 'in_plane_induced_convergence_reason'),
        ('induced_inflow_value_status', 'in_plane_induced_inflow_status'),
        ('induced_inflow_source', 'in_plane_induced_inflow_source'),
        *((f'{quantity}{suffix}', f'in_plane_{quantity}{suffix}')
          for quantity in ('cs0', 'cs1', 'cs2', 'cc1', 'cc2', 'tip_loss_factor', 'ground_effect_factor',
                           'washout', 'side_by_side_factor', 'tandem_factor', 'inflow_distribution',
                           'root_collective_rad', 'lateral_cyclic_wind_rad', 'longitudinal_cyclic_wind_rad', 'coning_rad',
                           'longitudinal_flap_rad', 'lateral_flap_rad', 'a_bar1_rate_rad_s', 'b_bar1_rate_rad_s',
                           'mast_a1_rad', 'mast_b1_rad')
          for suffix in ('', '_units', '_status', '_source', '_reason')),
        ('h_inflow_c1_per_rotor', 'in_plane_h_lambda_coefficient'),
        ('h_inflow_c1_status', 'in_plane_h_lambda_coefficient_status'),
        ('h_inflow_c1_source', 'in_plane_h_lambda_coefficient_source'),
        ('h_inflow_c1_reason', 'in_plane_h_lambda_coefficient_reason'),
        ('wind_mast_h_bar_n', 'rotor_h_bar_n'), ('h_bar_status', 'rotor_h_bar_n_status'),
        ('h_bar_source', 'rotor_h_bar_n_source'), ('h_bar_reason', 'rotor_h_bar_n_reason'),
        ('wind_mast_y_bar_n', 'rotor_y_bar_n'), ('y_bar_status', 'rotor_y_bar_n_status'),
        ('y_bar_source', 'rotor_y_bar_n_source'), ('y_bar_reason', 'rotor_y_bar_n_reason'),
        ('mast_t_n', 'rotor_t_n'), ('mast_t_status', 'rotor_t_status'), ('mast_t_source', 'rotor_t_source'),
        ('mast_t_reason', 'rotor_t_reason'),
        ('mast_h_n', 'rotor_h_n'), ('mast_h_status', 'rotor_h_status'), ('mast_h_source', 'rotor_h_source'),
        ('mast_h_reason', 'rotor_h_reason'),
        ('mast_y_n', 'rotor_y_n'), ('mast_y_status', 'rotor_y_status'), ('mast_y_source', 'rotor_y_source'),
        ('mast_y_reason', 'rotor_y_reason'),
        ('rotor_force_status', 'rotor_force_status'),
        ('held_phase1_thrust_n', 'thrust_n'), ('held_thrust_status', 'rotor_status'),
        ('held_thrust_source', 'rotor_source'),
        ('projected_forward_n', 'rotor_forward_n'), ('projected_up_n', 'rotor_up_n'),
        *((f'diagnostic_body_{axis}_force_{suffix}', f'rotor_body_{axis}_force_n{field}')
          for axis in PHASE2_BODY_AXES for suffix, field in (('n', ''), ('status', '_status'), ('source', '_source'), ('reason', '_reason'))),
        *((f'diagnostic_{axis}_arm_moment_{suffix}', f'rotor_cg_{axis}_arm_moment_nm{field}')
          for axis in PHASE2_MOMENT_AXES for suffix, field in (('nm', ''), ('status', '_status'), ('source', '_source'), ('reason', '_reason'))),
        *((f'axial_only_body_{axis}_n', f'rotor_body_{axis}_axial_contribution_n') for axis in PHASE2_BODY_AXES),
        *((f'axial_only_arm_{axis}_nm', f'rotor_cg_{axis}_axial_arm_contribution_nm') for axis in PHASE2_MOMENT_AXES),
        ('phase1_ct', 'thrust_coefficient'), ('phase1_ct_status', 'ct_status'), ('phase1_ct_source', 'ct_source'),
        ('phase1_calibration', 'rotor_calibration'),
        ('in_plane_assumptions', 'in_plane_state_assumptions'),
    )
    rotor_run_fields = ('phase2_force_balance_role', 'phase1_axial_projection_role', 'phase2_assumptions',
                        'body_velocity_mode', 'body_velocity_status', 'body_velocity_reason',
                        *PHASE2_PITCH_FIELDS,
                        'blocker_rotor', 'blocker_cg', 'phase2_hy_mode', 'phase2_allow_illustrative_hy')
    if result.get('hy_mode') == 'a31-reference':
        rotor_run_fields += XV15_TRIM_BENCHMARK['A31_HY_FIELDS']
    rotor_fields = ('phase2_time_s', 'rotor_side', 'rotor_model', 'trajectory_status', 'trajectory_source',
                    *(name for name, _ in rotor_columns),
                    'advance_ratio', 'advance_ratio_status', 'advance_ratio_source', 'advance_ratio_reason',
                    'c_rf', 'c_rf_status', 'c_rf_source', 'c_rf_reason', 'rotor_flow_source',
                    'rotor_flow_assumptions', 'first_missing_in_plane_input', 'unresolved_in_plane_inputs',
                    'rotor_flow_input_note', *rotor_run_fields)
    rotor_rows = []
    for row in rows:
        for side in ('left', 'right'):
            selected = {name: row.get(f'{side}_{key}') for name, key in rotor_columns}
            missing_in_plane = row.get(f'{side}_nasa_in_plane_missing_inputs', '')
            first_missing_input = ''
            if None in (selected['mast_h_n'], selected['mast_y_n']):
                first_blockers = (blocker for axis in ('h', 'y') if selected[f'mast_{axis}_n'] is None
                                  for blocker in report_blocker_items(row.get(f'{side}_nasa_rotor_{axis}_first_blockers', '')))
                first_missing_input = next(first_blockers, missing_in_plane.partition('; ')[0])
                if row.get('body_velocity_reason') == BODY_VELOCITY_SKIP_REASON or row.get('audit_record') == 'PREFLIGHT ONLY':
                    first_missing_input = row['blocker_in_plane_forces']
            rotor_rows.append(dict(selected | {key: row.get(key) for key in (*rotor_run_fields, *run_fields)},
                                   phase2_time_s=row['phase2_time_s'], rotor_side=side,
                                   rotor_model=row.get('rotor_model'), trajectory_status=row['trajectory_status'],
                                   trajectory_source=row.get('trajectory_source'), advance_ratio=row.get(f'mu_{side}'),
                                   advance_ratio_status=row.get(f'{side}_advance_ratio_status'),
                                   advance_ratio_source=row.get(f'{side}_advance_ratio_source'),
                                   advance_ratio_reason=row.get(f'{side}_advance_ratio_reason'),
                                   c_rf=row.get(f'c_rf_{side}'), c_rf_status=row.get(f'{side}_force_coefficient_status'),
                                   c_rf_source=row.get(f'{side}_force_coefficient_source'),
                                   c_rf_reason=row.get(f'{side}_force_coefficient_reason'),
                                   rotor_flow_source=row.get('rotor_flow_source'),
                                   rotor_flow_assumptions=row.get('rotor_flow_assumptions'),
                                   first_missing_in_plane_input=first_missing_input,
                                   unresolved_in_plane_inputs=missing_in_plane,
                                   rotor_flow_input_note=row.get('rotor_flow_input_note')))
    write_report('stage2_rotors.csv', rotor_fields, rotor_rows)

    aero_fields = (
        'audit_record', 'phase2_time_s', 'trajectory_status', 'trajectory_source', 'phase2_force_balance_role',
        'body_velocity_mode', 'body_velocity_status', 'body_velocity_reason',
        *PHASE2_PITCH_FIELDS, 'pitch_trim_airspeed_kt', 'pitch_trim_nacelle_deg', 'pitch_trim_rejected_speed_kt',
        'air_forward_mps', 'air_lateral_mps', 'air_up_mps', 'airspeed_mps', 'spatial_airspeed_mps', 'air_relative_velocity_status',
        'air_density_kg_m3', 'air_density_status',
        'gamma_deg', 'gamma_status', 'fuselage_alpha_deg', 'fuselage_alpha_status',
        'rotor_flow_correction_deg', 'rotor_flow_correction_status', 'rotor_flow_correction_reason',
        'wing_alpha_deg', 'wing_alpha_status', 'requested_mast_deg', 'requested_mast_status', 'table_mast_deg',
        'flap_deg', 'flaperon_deg', 'transition_flaps_status', 'mach',
        'cl', 'cd', 'q_pa', 'aero_reference_area_m2', 'lift_n', 'drag_n',
        'wing_forward_n', 'wing_up_n', 'wing_pylon_lookup_query', 'wing_pylon_lookup_status',
        'wing_cm', 'wing_pitch_wind_nm', 'wing_pitch_status', 'wing_pitch_reason', 'wing_pitch_source',
        'wing_freestream_area_m2', 'wing_freestream_status', 'wing_freestream_reason', 'wing_freestream_source',
        'wing_wake_status', 'wing_wake_reason', 'wing_wake_source', 'spinner_drag_n', 'spinner_status',
        'pylon_sideslip_drag_n', 'pylon_sideslip_status', 'pylon_interference_drag_n', 'pylon_interference_status',
        *(f'total_body_f{axis}_n{suffix}' for axis in 'xyz' for suffix in ('', '_status', '_reason')),
        *(f'total_body_{axis}_moment_nm{suffix}' for axis in PHASE2_MOMENT_AXES for suffix in ('', '_status', '_reason')),
        *(f'{key}_{axis}_{units}' for axis in 'xyz' for key, units in (
            ('body_gravity', 'n'), ('body_rate_coupling', 'mps2'))),
        *(f'available_body_f{axis}_subtotal_{suffix}' for axis in 'xyz' for suffix in ('n', 'components')),
        *(f'available_body_{axis}_moment_subtotal_{suffix}' for axis in PHASE2_MOMENT_AXES for suffix in ('nm', 'components')),
        'first_physics_blocker', 'blocker_airframe', 'blocker_moments',
        'aero_status', 'aero_reason', 'aero_source', 'aero_user_source', 'aero_validation',
        'aero_selected_model', 'aero_model_selection_source',
        *(f'{name}_lookup_{field}' for name in ('cl', 'cd')
          for field in ('kind', 'csv', 'source', 'rows', 'mach_band', 'interpolation', 'reason')),
    )
    write_report('stage2_aero.csv', aero_fields, companion_rows)


def report_final_state(transition, takeoff):
    state = transition['final_state']
    audit = transition['rows'][-1] if transition['rows'] else transition['preflight_audit']
    if transition['elapsed_s'] > 0 and transition.get('prescribed'):
        phase = 'PHASE 2 (PRESCRIBED KINEMATIC DEMONSTRATION)'
        motion_source = 'Prescribed constant-velocity trajectory.'
    elif transition['elapsed_s'] > 0:
        phase = 'PHASE 2 (ILLUSTRATIVE DEMONSTRATION)'
        motion_source = 'Forward and vertical values calculated by the illustrative planar force model. Right values held at the start state.'
    elif transition['retained_start'] == 'PHASE 2 INITIAL STATE RETAINED':
        phase = 'PHASE 2 (INITIAL STATE RETAINED)'
        motion_source = 'Phase 2 start state retained.'
    elif takeoff['elapsed_s'] > 0:
        phase = 'PHASE 1 (RETAINED STATE)'
        motion_source = f"Inherited from Phase 1 ({audit['phase1_handoff_model_status']})."
    else:
        phase = 'PHASE 1 (INITIAL STATE RETAINED)'
        motion_source = 'Phase 1 initial state retained.'
    print(f'\nFINAL STATE — {phase}')
    print('Position and velocity — ' + motion_source)
    if audit['phase2_start_nacelle_source'] == 'PRESCRIBED CONVERSION TARGET':
        print('Nacelles — prescribed conversion targets.')
    values = (state.height_agl_m, state.forward_distance_m, state.lateral_distance_m,
              state.forward_velocity_mps, state.lateral_velocity_mps, state.vertical_velocity_mps,
              state.left_nacelle_angle_deg, state.right_nacelle_angle_deg, state.elapsed_s)
    print_report_table(('AGL (m)', 'Fwd dist (m)', 'Right dist (m)', 'Fwd (m/s)', 'Right (m/s)', 'Up (m/s)',
                        'Nac L (deg)', 'Nac R (deg)', 'Total run (s)'),
                       [tuple(map(report_cell, values))])


def sample_nacelle_transition(takeoff_result, angle_pairs):
    """Untimed geometry samples with held Phase 1 thrust; never flight predictions.

    No inflow, RPM, collective or airspeed correction is inferred while tilting.
    Each pair is (left degrees, right degrees); no conversion rate is implied.
    """
    state = initialize_transition(takeoff_result)
    samples = []
    for left_angle, right_angle in angle_pairs:
        validate_transition_angle(left_angle)
        validate_transition_angle(right_angle)
        left = rotor_force_body_n(state.left_proprotor_thrust_n, left_angle)
        right = rotor_force_body_n(state.right_proprotor_thrust_n, right_angle)
        samples.append(dict(left_nacelle_angle_deg=left_angle, right_nacelle_angle_deg=right_angle,
                            left_force_body_n=left, right_force_body_n=right,
                            forward_rotor_force_n=None if left is None or right is None else left[0] + right[0],
                            upward_rotor_force_n=None if left is None or right is None else -left[2] - right[2],
                            wing_lift_status='UNAVAILABLE', drag_status='UNAVAILABLE'))
    mass = takeoff_result['takeoff_mass_kg']
    return dict(starting_state=state, final_state=state, samples=samples,
                aircraft_weight_n=None if mass is None else mass * G,
                trajectory_status='BLOCKED', rotor_model=takeoff_result['rotor_model'])


def report_transition(result):
    print('\nOPTIONAL NACELLE GEOMETRY SAMPLES')
    state = result['starting_state']
    print('\n--- Initial aircraft state ---')
    print('DEMO ONLY — UNVALIDATED: these untimed angle samples advance no trajectory; thrust is held and rotor/wing dynamics are omitted.')
    for label, value, unit in (
        ('STARTING ALTITUDE', state.height_agl_m, 'm'),
        ('STARTING VERTICAL SPEED', state.vertical_velocity_mps, 'm/s'),
        ('STARTING FORWARD SPEED', state.forward_velocity_mps, 'm/s'),
        ('ELAPSED SIMULATION TIME', state.elapsed_s, 's'),
    ):
        print(f'{label:<23}: {format_quantity(value, unit)}')
    for sample in result['samples']:
        print('\n--- Transition configuration ---')
        for label, key in (('LEFT NACELLE ANGLE', 'left_nacelle_angle_deg'),
                           ('RIGHT NACELLE ANGLE', 'right_nacelle_angle_deg')):
            print(f'{label:<23}: {format_number(sample[key])}°')
        print('\n--- Rotor performance ---')
        for label, value in (
            ('LEFT PROPROTOR', state.left_proprotor_thrust_n),
            ('RIGHT PROPROTOR', state.right_proprotor_thrust_n),
            ('TOTAL UPWARD THRUST', sample['upward_rotor_force_n']),
            ('TOTAL FORWARD THRUST', sample['forward_rotor_force_n']),
        ):
            print(f'{label:<23}: {format_quantity(value, "N")}')
        print('\n--- Aircraft response ---')
        print(f'{"AIRCRAFT WEIGHT":<23}: {format_quantity(result["aircraft_weight_n"], "N")}')
        for label, status in (
            ('WING LIFT', sample['wing_lift_status']),
            ('AERODYNAMIC DRAG', sample['drag_status']),
            ('NET FORWARD FORCE', 'UNAVAILABLE'),
            ('NET VERTICAL FORCE', 'UNAVAILABLE'),
            ('FORWARD ACCELERATION', 'UNAVAILABLE'),
            ('VERTICAL ACCELERATION', 'UNAVAILABLE'),
        ):
            print(f'{label:<23}: {status}')
        print('\n--- Simulation status ---')
        print(f'{"TRANSITION STATUS":<23}: FORCE DECOMPOSITION ONLY')
        print(f'{"TRAJECTORY":<23}: NOT SIMULATED')
        print(f'{"SIMULATED TIME":<23}: {format_quantity(state.elapsed_s, "s")}')
    print('\n--- Model limitations ---')
    if result['rotor_model'] == 'prototype-collective':
        print('Collective-to-thrust model: see the selected Phase 1 calibration status for each rotor.')
    elif result['rotor_model'] == 'prototype-fixed-ct':
        print('Fixed-CT model: illustrative assumption; not validated XV-15 performance.')
    else:
        print('Rotor model: see Phase 1 force availability and calibration status.')
    print('Final rotor thrust held fixed during angle sampling; level aircraft assumed.')
    print('Wing lift and drag unavailable, not zero; net forces and accelerations unavailable.')
    print('Aerodynamic effects excluded: inflow corrections, rotor/wing interference and other airframe loads.')
    print('Provisional angle range: 0–90°; untimed samples are not a validated conversion procedure.')
    print('These optional angle samples advance neither time nor motion.')


def report_takeoff(result):
    balance, motion = result['balance'], result['motion']
    print('\n--- Rotor performance ---')
    for label, value in (('LEFT PROPROTOR', result['left']['value']),
                         ('RIGHT PROPROTOR', result['right']['value']),
                         ('TOTAL VERTICAL', balance.get('total_rotor_vertical_force_n'))):
        print(f'{label:<23}: {format_quantity(value, "N", reason="rotor model inputs missing")}')
    print('\n--- Aircraft response (up positive) ---')
    for label, value, unit in (
        ('TAKEOFF MASS', result['takeoff_mass_kg'], 'kg'),
        ('AIRCRAFT WEIGHT', balance.get('aircraft_weight_n'), 'N'),
        ('NET VERTICAL FORCE', balance.get('net_vertical_force_n'), 'N'),
        ('VERTICAL ACCEL.', motion['vertical_acceleration_mps2'], 'm/s²'),
    ):
        print(f'{label:<23}: {format_quantity(value, unit, reason="force balance unavailable")}')
    if result.get('rotor_model') == 'prototype-fixed-ct' and balance.get('net_vertical_force_n') is not None:
        margin_percent = 100 * balance['net_vertical_force_n'] / balance['aircraft_weight_n']
        print(f'Prototype force excess / weight: {margin_percent:.3f}% (excluded-load assumption).')
        if abs(margin_percent) < 1:
            print('Almost weight-balanced; no substantial takeoff margin. Any motion is a simplified mechanics result.')
    print(f"TAKEOFF STATUS         : {motion['takeoff_status']}")
    print(f"Phase 1 force calculation: {motion['status']}")


def report_xv15_calculations(aircraft, takeoff):
    """Reference calculations for the design configuration, independent of the dynamics."""
    def show(label, value, unit, *, status='CALCULATED', missing='required input missing or invalid'):
        if value is None:
            print(f'  {label}: UNAVAILABLE — {missing}')
        else:
            places = 4 if unit == 'dimensionless' else 2
            print(f'  {label}: {status} — {format_quantity(value, unit, places)}')

    print('\nXV-15 DESIGN-CONFIGURATION CALCULATIONS')
    diameter_ft = aircraft.rotor_diameter_ft
    chord_ft = aircraft.blade_chord_ft
    blades = aircraft.rotor_blades_per_hub
    rpm = aircraft.hover_rotor_rpm
    if all(value is not None and value > 0 for value in (diameter_ft, blades, chord_ft, rpm)):
        print(f'  Provisional geometry inputs — {diameter_ft:g} ft diameter, {blades:g} blades per rotor, '
              f'{chord_ft * 12:g} in chord, {rpm:g} hover RPM.')
    radius_m = diameter_ft * .3048 / 2 if diameter_ft is not None and diameter_ft > 0 else None
    omega = math.tau * rpm / 60 if rpm is not None and rpm > 0 else None
    chord_m = chord_ft * .3048 if chord_ft is not None and chord_ft > 0 else None
    show('Disk area per rotor', None if radius_m is None else math.pi * radius_m**2, 'm²',
         missing='rotor diameter missing or invalid')
    show('Hover tip speed', None if radius_m is None or omega is None else omega * radius_m, 'm/s',
         missing='diameter or hover RPM missing or invalid')
    show('Geometric solidity', rotor_solidity(blades, chord_m, radius_m), 'dimensionless',
         missing='diameter, chord or blade count missing or invalid')

    weight = takeoff['balance'].get('aircraft_weight_n')
    download = aircraft.hover_download_fraction
    if weight is None or download is None or not 0 <= download < 1:
        show('Conditional hover thrust baseline', None, 'N', missing='weight or download fraction missing or invalid')
    else:
        total = weight / (1 - download)
        print(f'  Hover baseline — provisional {download:.1%} download, flaps deflected, equal rotor sharing.')
        show('Total rotor thrust required', total, 'N')
        show('Thrust required per rotor', total / 2, 'N')
        show('Downward wing download', total * download, 'N')
        print('  Thrust requirement from weight balance; this estimate does not use the run’s blade collective-pitch inputs.')

    power_limit = aircraft.hover_drive_engine_limit_shp
    if power_limit is None or power_limit <= 0 or omega is None:
        show('Hover shaft torque per rotor', None, 'N·m', missing='installed power reference or hover RPM missing or invalid')
    else:
        total_shp = .65 * (2 * power_limit)
        print(f'  Torque basis — provisional 65% of {2 * power_limit:,.0f} SHP total, treated as mast power with an equal split.')
        show('Hover shaft torque per rotor', total_shp * SHP_TO_W / (2 * omega), 'N·m', status='APPROXIMATE')

    angle = takeoff['nacelle_angle_deg']
    angle_display = 'UNAVAILABLE' if angle is None else f'{angle:g}°'
    print(f'  Phase 1 rotor components (forward/up) at {angle_display}, with 0° forward and 90° vertical.')
    projection_status = 'CALCULATED from selected rotor thrust; calibration shown in model status'
    vectors = [rotor_force_body_n(takeoff[side]['value'], angle) for side in ('left', 'right')]
    for side, vector in zip(('Left', 'Right'), vectors):
        if vector is None:
            print(f'  {side}: UNAVAILABLE — rotor thrust or nacelle angle missing')
        else:
            print(f'  {side}: {projection_status} — {format_number(vector[0])} / {format_number(-vector[2])} N')
    if any(vector is None for vector in vectors):
        print('  Total: UNAVAILABLE — both rotor projections required')
    else:
        forward = sum(vector[0] for vector in vectors)
        up = -sum(vector[2] for vector in vectors)
        print(f'  Total: {projection_status} — {format_number(forward)} / {format_number(up)} N')


def report_data_status(takeoff, aircraft, polar):
    print('\nMODEL RESULTS AND DATA STATUS')
    print('XV-15 flight validation: NOT VALIDATED; calculated results alone do not establish validation.')
    rotors = [takeoff[side] for side in ('left', 'right')]
    model = takeoff['rotor_model']
    statuses = []
    for side, rotor in zip(('Left', 'Right'), rotors):
        value = rotor['value']
        provenance = rotor.get('source_status') or rotor.get('calibration_status') or ''
        status = 'ILLUSTRATIVE; software test only' if 'ILLUSTRATIVE' in provenance else rotor['status']
        statuses.append(status)
        if model == 'prototype-collective':
            print(f'{side} collective-pitch input: '
                  f'{format_quantity(rotor.get("theta_deg"), "deg", places=1)} — blade pitch, separate from nacelle direction.')
            print(f'{side} collective-to-thrust calibration: '
                  f'{rotor.get("calibration_status", "NOT REPORTED")}')
            print(f'  Experimental validation: {rotor.get("experimental_validation_status", "NOT REPORTED")}')
        if value is None:
            print(f'{side} rotor thrust: UNAVAILABLE | model: {model}')
            print(f"  {rotor['reason']}")
        else:
            print(f'{side} rotor thrust: {value:,.2f} N — {status} | model: {model}')

    if all(rotor['value'] is not None for rotor in rotors):
        total = sum(rotor['value'] for rotor in rotors)
        status = 'ILLUSTRATIVE; software test only' if any(label.startswith('ILLUSTRATIVE') for label in statuses) else 'CALCULATED'
        print(f'Total rotor thrust: {total:,.2f} N — {status} | model: {model}')
    else:
        print(f'Total rotor thrust: UNAVAILABLE — both rotor values are required | model: {model}')
    print('  Basis: sum of left and right rotor-axis magnitudes.')
    if model != 'prototype-collective':
        print('Collective-pitch input: NOT USED by the selected rotor model; separate left/right inputs are available in prototype-collective mode.')
    if takeoff['motion']['status'] != 'CALCULATED':
        print(f"Phase 1 blocker: {takeoff['balance']['reason']}")
        if takeoff['elapsed_s'] == 0:
            print('Phase 1 takeoff not simulated.')
    inputs = ('design_gross', 'nacelle_angle_deg', 'wing_area_ft2')
    if isinstance(polar, TransitionPolar):
        inputs += ('wing_incidence_deg',)
    for name in inputs:
        record = aircraft.diagnostics[name]
        if record['value'] is None:
            print(f"{name}: UNAVAILABLE — {record['file']} :: {record['path']} — {record['reason']}")
    print('\nAIRCRAFT DATA AND MODEL LIMITS')
    if model == 'prototype-collective':
        print('XV-15 collective-to-thrust calibration: see each rotor’s selected calibration above; blade-pitch input alone does not establish calibrated or validated XV-15 thrust.')
    else:
        print('XV-15 collective-to-thrust calibration: NOT USED by the selected rotor model.')
    print(f'XV-15 transition performance maps: MISSING — {AIRCRAFT_TRANSITION_BLOCKER}')
    print('Density coverage: full XV-15 rotor/wing performance across densities is not established; the run accepts density as a separate, constant input.')
    print('Wing force coverage: validated XV-15 forces across AoA and configurations are not established; calculated AoA alone does not supply coefficients.')
    print('Rotor mast power: UNAVAILABLE — commanded shaft power and power split are unknown.')
    print('Phase 1 wing loads, ground effect and wind response: NOT MODELED.')
    print('Phase 2 rotor inflow/RPM response, ground effect, wake-immersed wing loads, other airframe loads, '
          'power limits, lateral motion and attitude dynamics: NOT MODELED.')


def report_takeoff_diagnostics(result, verbose=False):
    print('\nTAKEOFF PHYSICS')
    for name in ('left', 'right', 'balance', 'motion'):
        row = result[name]
        print(f"  {name}: {row['status']} — {row['reason']}")
    if result.get('rotor_model') == 'prototype-fixed-ct':
        print('  Other vertical loads: EXCLUDED — ' + PROTOTYPE_EXCLUSIONS)
        print('  Rotor model: ' + PROTOTYPE_LABEL)
    elif result.get('rotor_model') == 'prototype-collective':
        print('  Other vertical loads: ' + COLLECTIVE_EXCLUSIONS)
    elif result['other_vertical_force_n'] is None:
        print('  Other vertical loads: UNAVAILABLE — ground effect, wing download and drag not established for ground liftoff.')
    else:
        print(f"  Other vertical loads: CALCULATED — explicit force provider: {result['other_vertical_force_n']} N")
    if result.get('rotor_model') == 'prototype-collective':
        print('  Rotor model: prototype-collective — local linear CT; experimental validation: NOT VALIDATED')
    elif result.get('rotor_model') != 'prototype-fixed-ct':
        print('  Rotor model: NOT IMPLEMENTED — supported CT/CQ or equivalent performance map required.')
    print('  Shaft power: UNAVAILABLE — engine rating is not commanded rotor mast power; power split and operating conditions unresolved.')
    print(f'  Nacelle convention: 90° vertical, 0° forward; NASA TM-81244 printed p. 4 / PDF p. 6; {NACELLE_SOURCE}')
    if verbose:
        print('  Selected loading: XML design_gross lb × 0.45359237 = mass kg; weight = mass × 9.80665 N.')
        print('  Thrust body vector = (T cos(beta), 0, -T sin(beta)); level aircraft, vertical translation only.')
        print('  F_net,up = T_L sin(beta_L) + T_R sin(beta_R) + F_other,up - m g.')
        print('  Ground support = max(0, -F_net,up) while grounded and stationary.')
        print('  Constant-force integration: h += v dt + 0.5 a dt²; v += a dt; clamp ground crossings.')
        print('  No OGE 7% download or reported 93% efficiency is silently applied to runway liftoff.')


def report_run_footer(takeoff, transition, polar):
    """Print a compact run interpretation from existing run/audit fields."""
    row = transition['rows'][-1] if transition['rows'] else transition['preflight_audit']
    mode = row.get('phase2_requested_mode')
    if mode == 'STRICT PHYSICS':
        blocker = transition.get('first_blocker') or transition.get('reason') or 'complete supported aircraft loads and motion inputs'
        if row.get('blocker_initial_state'):
            blocker = row['blocker_initial_state'].split(' | ')[0]
        if len(blocker) > 140:
            blocker = blocker[:137].rstrip() + '...'
        elapsed = transition.get('elapsed_s', 0)
        advanced = 'no Phase 2 trajectory advanced' if elapsed <= 0 else f"Phase 2 advanced for {elapsed:g}/{transition['requested_s']:g} s"
        print('\nSTRICT PHYSICS — UNVALIDATED')
        print(f'{advanced}; blocked by {blocker}.')
        print('Major missing physics: complete forces, moments/inertia and control histories are unavailable.')
        return
    if mode == 'PRESCRIBED KINEMATIC':
        elapsed = transition.get('elapsed_s', 0)
        conversion = transition.get('conversion')
        if elapsed > 0:
            advanced = f"prescribed motion advanced for {elapsed:g}/{transition['requested_s']:g} s"
        elif conversion and conversion.get('status') == 'COMPLETED':
            advanced = 'prescribed nacelle conversion completed; no force-integration trajectory advanced'
        else:
            advanced = 'prescribed path was not advanced'
        print('\nPRESCRIBED MOTION — UNVALIDATED')
        print(f'{advanced}; forces, H/Y and wake loads are diagnostic rather than used to advance the path.')
        print('Major missing physics: supported 6-DOF response, rotor-induced effects and matched forces/moments/control histories.')
        return
    fixture = any(takeoff[side].get('ct_status') == 'ASSUMED' or illustrative_rotor_status(
        takeoff[side].get('source_status') or takeoff[side].get('calibration_status')) for side in ('left', 'right'))
    assumptions = []
    if fixture:
        assumptions.append('Phase 1 uses synthetic thrust')
    if transition.get('demonstration'):
        assumptions.append('Phase 2 holds that thrust')
    elif transition.get('force_model'):
        assumptions.append('Phase 2 holds modeled thrust')
    if polar is None:
        assumptions.append('constant illustrative wing coefficients')
    if all(row.get(f'{side}_rotor_rpm_status') == HELD_HOVER_RPM_STATUS for side in ('left', 'right')):
        assumptions.append('fixed RPM')
    if row.get('body_rate_mode') == 'fixed':
        assumptions.append('zero body rates')
    elif row.get('body_rate_mode') == 'prescribed':
        assumptions.append('prescribed body rates for airflow')
    elapsed = transition.get('elapsed_s', 0)
    advanced = f"Phase 2 illustrative trajectory advanced {elapsed:g}/{transition['requested_s']:g} s" if elapsed > 0 else 'no illustrative trajectory advanced'
    assumptions_text = '; '.join(dict.fromkeys(assumptions)) if assumptions else 'illustrative force assumptions'
    print('\nDEMO ONLY — UNVALIDATED')
    print(f'{advanced}; {assumptions_text}.')
    print('The planar demonstration omits installed wake loads and full aircraft dynamics.')


def report_run_summary(transition, takeoff, end_angles):
    row = transition['rows'][0] if transition['rows'] else transition['preflight_audit']
    print('\nRUN SUMMARY')
    print('XV-15 helicopter-mode vertical takeoff, prescribed nacelle conversion and forward flight. '
          'Flight validation — UNVALIDATED.')
    print(f"Rotor model — {takeoff['rotor_model']} ({row['rotor_model_status']})")
    if takeoff['rotor_model'] == 'prototype-fixed-ct':
        print(PROTOTYPE_LABEL)
    print(f"Timestep — {row['timestep_s']:g} s ({row['timestep_status']}) | "
          f"Target nacelles — {end_angles[0]:g}° L / {end_angles[1]:g}° R ({row['transition_end_status']})")
    report_phase2_pitch(transition['rows'][-1] if transition['rows'] else row)
    print(f"Phase 2 body-axis air-relative velocity mode — {row['body_velocity_mode']} | {row['body_velocity_mode_source']}")
    if row['body_velocity_mode'] == 'SKIP':
        print(f"  U, V, W — {row['body_velocity_status']} | {row['body_velocity_reason']}")
    rate_mode = row.get('body_rate_mode')
    if rate_mode:
        source = row['body_rate_mode_source']
        status = row['body_rate_input_status']
        input_source = row['body_rate_input_source']
        labels = {'fixed': 'FIXED', 'prescribed': 'PRESCRIBED', 'initial-only': 'INITIAL DIAGNOSTIC'}
        print(f'Phase 2 body-rate mode — {labels[rate_mode]} | {source}')
        if rate_mode == 'fixed':
            print(f'  p = q = r = 0 rad/s | {status} | {input_source}')
        else:
            rates = tuple(row[f'phase2_selected_{axis}_rad_s'] for axis in 'pqr')
            deg_s = ', '.join(f'{math.degrees(rate):.6g}' for rate in rates)
            rad_s = ', '.join(f'{rate:.6g}' for rate in rates)
            print(f'  (p, q, r) = ({deg_s}) deg/s = ({rad_s}) rad/s | {status} | {input_source}')
        if rate_mode == 'prescribed' and row['body_velocity_mode'] == 'CALCULATE':
            print('  Prescribed rates correct rotor airflow at each evaluation. The selected attitude is independent of those rates.')
    inputs = (
        ('Air density (kg/m³)', 'air_density_kg_m3', 'air_density_status'),
        ('Wind speed (m/s)', 'wind_speed_mps', 'wind_speed_status'),
        ('Wind FROM (° true)', 'wind_from_deg', 'wind_from_status'),
        ('Temperature (°C)', 'temperature_c', 'temperature_status'),
    )
    print_report_table(('Input', 'Value', 'Status'),
                       [(label, report_cell(row[key]), row[status]) for label, key, status in inputs])
    print('Blank table cells indicate unavailable values.')


def report_takeoff_summary(result, duration_s):
    balance, motion = result['balance'], result['motion']
    print('\nPHASE 1 — HELICOPTER TAKEOFF')
    print(f"Phase 1 elapsed: {result['elapsed_s']:.6g} / {duration_s:.6g} s")
    print(f"TAKEOFF STATUS         : {motion['takeoff_status']}")
    print(f"Retained state — {motion['height_agl_m']:.4g} m AGL, {motion['vertical_velocity_mps']:.4g} m/s up")
    if any(result[side].get('ct_status') == 'ASSUMED' or illustrative_rotor_status(
            result[side].get('source_status') or result[side].get('calibration_status')) for side in ('left', 'right')):
        print('Phase 1 trajectory — ILLUSTRATIVE / SOFTWARE FIXTURE')
    print(f"Vertical force balance — {balance['status']}")
    values = (result['takeoff_mass_kg'], balance.get('aircraft_weight_n'),
              balance.get('total_rotor_vertical_force_n'), balance.get('net_vertical_force_n'),
              motion['vertical_acceleration_mps2'])
    print_report_table(('Mass (kg)', 'AIRCRAFT WEIGHT (N)', 'Rotor up (N)', 'Net up (N)', 'Accel up (m/s²)'),
                       [tuple(map(report_cell, values))])
    comparisons = []
    for side in ('left', 'right'):
        ct = result[side].get('thrust_coefficient')
        status = cr177436_hover_ct_comparison(ct)
        if status.startswith('ABOVE'):
            comparisons.append(f'{side} C_T={ct:g} ({status.lower()})')
    if comparisons:
        print('CR-177436 isolated metal-blade hover comparison — ' + ', '.join(comparisons))
        print(f'Reported alternating loads rose above C_T={HOVER_CT_ALTERNATING_LOAD_ONSET:g}. '
              f'Suggested hover maximum C_T≈{HOVER_CT_SUGGESTED_MAXIMUM:g} is specific to the hover evidence.')
    if motion['status'] != 'CALCULATED':
        print('Phase 1 blocker')
        print_report_bullets(report_blocker_items(balance['reason']))
        if result['elapsed_s'] == 0:
            print('Phase 1 takeoff not simulated.')


def report_tip_mach(row, *, evaluated, stop_reason=''):
    print('\nROTOR TIP MACH')
    print('Tip Mach is blade-tip speed relative to the air divided by the local speed of sound a.')
    print('Rotational-only hover reference M_tip = ΩR/a, with Ω = 2π × RPM / 60.')
    print('Combined tip Mach estimates the advancing side using aircraft airspeed Vₜ (NASA CR-166536 p. A-21).')
    print('Mast βₘ = 90° − nacelle angle. βₘ is 0° in hover and 90° in airplane mode.')
    if not evaluated:
        print('  Phase 2 tip Mach — NOT EVALUATED')
        print_report_bullets(report_blocker_items(stop_reason))
        return
    if 'air_speed_of_sound_mps' not in row:
        print('  Phase 2 tip Mach — UNAVAILABLE (no rotor tip-speed evaluation)')
        return

    print(f'  Last evaluation at Phase 2 t = {row["phase2_time_s"]:g} s')
    print('  Combined tip Mach = √((Vₜ + Ω′R cos βₘ)² + (Ω′R sin βₘ)²) / a')
    radius, temperature, sound_speed, airspeed = (row.get(key) for key in (
        'rotor_radius_m', 'temperature_c', 'air_speed_of_sound_mps', 'rotor_cg_airspeed_mps'))
    inputs = (
        ('Rotor radius R', radius, 'm', 'requires positive rotor diameter in rotor.xml'),
        ('Air temperature', temperature, '°C', 'requires a finite temperature in °C'),
        ('Local speed of sound a', sound_speed, 'm/s', row.get('air_speed_of_sound_reason') or 'requires T > −273.15 °C'),
        ('Aircraft airspeed Vₜ', airspeed, 'm/s', row.get('rotor_cg_airspeed_reason') or 'requires air-relative velocity'),
    )
    for label, value, unit, reason in inputs:
        print(f'  {label} — {format_quantity(value, unit, places=4, reason=reason)}')
    if airspeed is not None and row.get('body_velocity_mode') == 'SKIP':
        print('  CG airspeed uses the ground-velocity and wind vectors directly.')

    values = []
    for side in ('left', 'right'):
        numbers = (row.get(f'{side}_{key}') for key in (
            'rotor_rpm', 'rotor_omega_rad_s', 'beta_m_deg', 'rotor_shaft_tip_speed_mps',
            'rotor_rotational_tip_mach', 'rotor_tip_mach'))
        values.append(tuple(f'{value:.6g}' if value is not None else '—' for value in numbers))
    labels = ('Shaft RPM', 'Shaft Ω (rad/s)', 'Mast βₘ (°)', 'Shaft ΩR (m/s)',
              'Rotational-only tip Mach', 'Combined tip Mach estimate')
    print_report_table(('Rotor inputs and results', 'Left', 'Right'), list(zip(labels, *values)))
    for side in ('left', 'right'):
        reason = row.get(f'{side}_rotor_tip_mach_reason')
        if reason:
            print(f'  {side.title()} combined tip Mach — UNAVAILABLE')
            details = {
                'CG airspeed V_T': 'Aircraft airspeed Vₜ requires an air-relative velocity.',
                'shaft speed Ω and radius': 'Shaft tip speed ΩR requires positive RPM and rotor diameter.',
                'mast angle β_m': 'Mast angle βₘ requires a nacelle angle in [0°, 90°].',
                'speed of sound': 'Speed of sound a requires air temperature above −273.15 °C.',
            }
            print_report_bullets((details.get(item, item) for item in reason.split(', ')), indent='    ')


def check_nasa_wing_lookup():
    """Check the known Appendix B point directly through the NASA polar loader."""
    alpha, mast, mach = 0, 90, 0.1
    flap_pair = (40, 25)
    expected = (('CL', 1.18, 'Table 4-II p. B-37'), ('CD', 0.141, 'Table 4-IV p. B-42'))
    print(f'{XV15WingPylonPolar.source} — standalone wing-pylon lookup')
    print(f'Query — αW {alpha}° | βₘ {mast}° | Mach {mach:g} | flap {flap_pair[0]}° | flaperon {flap_pair[1]}°')
    try:
        polar = XV15WingPylonPolar.load(flap_pair)
    except (OSError, ValueError) as exc:
        print(f'FAIL — unable to load NASA wing-pylon data ({exc})')
        return 1

    trace = {}
    selected, reason = polar.evaluate(alpha, mast, mach, allow_partial=True, trace=trace)
    values = selected[0] if selected is not None else (None, None)
    all_passed = True
    for value, (name, expected_value, expected_source) in zip(values, expected):
        prefix = f'{name.lower()}_lookup_'
        kind, source = trace[prefix + 'kind'], trace[prefix + 'source']
        passed = value == expected_value and kind == 'exact' and source == expected_source
        all_passed &= passed
        if value is None:
            print(f'  {name} — unavailable | FAIL')
            print(f"    {trace[prefix + 'reason'] or reason}")
        else:
            print(f"  {name} = {value:g} | {kind} | {source} | {'PASS' if passed else 'FAIL'}")
            print(f"    {trace[prefix + 'csv']} | {trace[prefix + 'rows']}")
        if not passed:
            print(f'    Expected {expected_value:g} | exact | {expected_source}')
    print('Overall — ' + ('PASS' if all_passed else 'FAIL'))
    return 0 if all_passed else 1


def report_coefficient_lookup(transition, polar):
    rows = transition['rows']
    nasa = isinstance(polar, XV15WingPylonPolar)
    print('\nWING/AERO STATUS')
    if nasa:
        print(f'Coefficient model — {polar.source} wing-pylon lookup')
        flap, flaperon = polar.flap_pair
        print(f'  Flap {flap:g}° · flaperon {flaperon:g}° throughout Phase 2')
    elif polar is None:
        print('Coefficient model — illustrative software-test constants')
    else:
        print(f'Coefficient model — user polar {Path(polar.source).name} | {polar.status}')
        if polar.user_source:
            print(f'  Source metadata — {polar.user_source}')
    if not rows:
        print('  CL/CD lookup — NOT QUERIED' if nasa else '  CL/CD — NOT EVALUATED')
        print('  Phase 2 wing forces — NOT EVALUATED')
        print_report_bullets(report_blocker_items(transition['first_blocker'] or transition['reason']), indent='    ')
        return

    labels = {'exact': 'NASA exact table entry', 'interpolated': 'NASA table interpolation',
              'illustrative constant': 'illustrative constant', 'user table exact': 'exact user-table entry',
              'user table interpolated': 'user-table interpolation', 'unavailable': 'unavailable'}

    def query_value(row, key, suffix=''):
        value = row.get(key)
        return 'unavailable' if value is None else f'{value:.6g}{suffix}'

    displayed = rows if len(rows) <= 3 else (rows[0], rows[-1])
    if len(displayed) < len(rows):
        print(f'  First and last of {len(rows)} evaluations. See stage2_aero.csv for every evaluation.')
    for row in displayed:
        query = [f"Phase 2 t = {row['phase2_time_s']:g} s"]
        if polar is not None:
            query.append(f"wing AoA {query_value(row, 'wing_alpha_deg', '°')}")
        if nasa:
            query.extend((f"βₘ {query_value(row, 'beta_m_deg', '°')}", f"Mach {query_value(row, 'mach')}"))
        print('  ' + ' · '.join(query))
        if row['wing_alpha_deg'] is not None:
            print(f"    AoA basis — {row['wing_alpha_status']}")
        if nasa:
            query_status = row.get('wing_pylon_lookup_query', 'NOT QUERIED')
            print(f"    CL/CD lookup — {query_status} | {row['wing_pylon_lookup_status']}")
            if query_status == 'NOT QUERIED':
                reason = compact_aero_reason(row) or row.get('aero_first_blocker')
                print_report_bullets(report_blocker_items(reason), indent='      ')
                continue
        for name in ('cl', 'cd'):
            value, kind = row.get(name), row[f'{name}_lookup_kind']
            text = labels[kind] if value is None else f'{value:.6g} — {labels[kind]}'
            if row.get(f'{name}_lookup_interpolation'):
                text += f" ({row[f'{name}_lookup_interpolation']})"
            source = row.get(f'{name}_lookup_source')
            if source:
                text += f" · {source}" if value is not None else f" · eligible tables {source}"
            print(f'    • {name.upper()} — {text}')
            filename = row.get(f'{name}_lookup_csv')
            table_rows = row.get(f'{name}_lookup_rows')
            if filename:
                print(f'      {filename}' + (f' · {table_rows}' if table_rows else ''))
            if row.get(f'{name}_lookup_mach_band'):
                for band in row[f'{name}_lookup_mach_band'].split(' | '):
                    print(f'      Mach band — {band}')
            if value is None:
                reason = row.get(f'{name}_lookup_reason') or row.get('aero_first_blocker') or compact_aero_reason(row)
                print_report_bullets(report_blocker_items(reason), indent='      ')
    final = rows[-1]
    loads = (final['lift_n'], final['drag_n'])
    load_status = ('CALCULATED' if None not in loads else
                   'UNAVAILABLE' if loads == (None, None) else 'PARTIAL')
    print(f'Wing forces at last evaluation — {load_status}')
    if final['cl'] is not None and final['cd'] is not None:
        print_report_bullets(report_blocker_items(final['aero_reason']))


def report_status_summary(takeoff, transition, polar, *, verbose=False):
    evaluated = transition['rows']
    row = evaluated[-1] if evaluated else transition['preflight_audit']
    hy_mode = transition.get('hy_mode')
    print('\nROTOR STATUS')
    rotor_rows = []
    for side in ('left', 'right'):
        rotor = takeoff[side]
        provenance = rotor.get('source_status') or rotor.get('calibration_status') or ''
        basis = 'ILLUSTRATIVE' if 'ILLUSTRATIVE' in provenance else provenance
        rotor_rows.append((side.title(), report_cell(rotor['value']), rotor['status'],
                           report_cell(rotor.get('thrust_coefficient')), rotor.get('ct_status', 'UNAVAILABLE'), basis))
    print_report_table(('Rotor', 'Phase 1 T (N)', 'Thrust status', 'C_T', 'C_T status', 'Model basis'), rotor_rows)
    for side in ('left', 'right'):
        rotor = takeoff[side]
        if rotor['value'] is None:
            print(f'{side.title()} thrust blocker')
            print_report_bullets(report_blocker_items(rotor['reason']))
    if not evaluated:
        print('Phase 2 rotor flow — NOT EVALUATED')
    elif 'rotor_radius_m' in row:
        geometry = [('Radius (m)', 'rotor_radius_m'), ('Blades per rotor', 'rotor_blade_count'),
                    ('Solidity', 'rotor_solidity')]
        print('Rotor geometry')
        print_report_table([label for label, _ in geometry],
                           [tuple(report_cell(row.get(key)) for _, key in geometry)])
        print('External hub flow — CR-166536 Appendix A')
        print_report_table(('Rotor', 'Effective Ω′R (m/s)', 'μ', 'λ₀', 'ξ (rad)', 'Ratios / azimuth status'), [
            (side.title(), *(report_cell(row.get(key)) for key in (
                f'{side}_in_plane_effective_tip_speed_mps',
                f'mu_{side}', f'{side}_in_plane_lambda_zero', f'{side}_wind_azimuth_rad')),
             ' / '.join(dict.fromkeys(row.get(f'{side}_{key}_status', 'UNAVAILABLE') for key in (
                 'advance_ratio', 'in_plane_lambda_zero', 'wind_azimuth'))))
            for side in ('left', 'right')])
        if not verbose:
            for side in ('left', 'right'):
                for frame, key in (('body', 'hub_velocity_body'), ('mast', 'hub_velocity')):
                    components = ', '.join(report_cell(row.get(f'{side}_hub_{axis}_{frame}_mps')) or '—'
                                           for axis in 'uvw')
                    print(f'{side.title()} hub U/V/W ({frame}) — ({components}) m/s'
                          f' | {row[f"{side}_{key}_status"]} | {row[f"{side}_{key}_source"]}')
        blocker = row.get('body_rate_geometry_blocker')
        gate = transition['first_blocker'] or transition['reason']
        if blocker and blocker not in gate:
            print('Prescribed-rate hub airflow blocker')
            print_report_bullets(report_blocker_items(blocker))
        if all(row.get(f'{side}_rotor_rpm_status') == HELD_HOVER_RPM_STATUS for side in ('left', 'right')):
            print('RPM — XML-SOURCED / HELD FIXED (design hover input)')
        if row.get('rotor_flow_status'):
            print(f"Rotor inputs for wing AoA correction — {row['rotor_flow_status']}")
    if hy_mode == 'equation':
        print('H/Y equation mode — NASA CR-166536 method selected')
    elif hy_mode == 'a31-reference':
        print('H/Y mode — NASA A-31 reference display selected')
    elif hy_mode == 'illustrative':
        print(f'H/Y mode — {ILLUSTRATIVE_HY_SOURCE} | {ILLUSTRATIVE_ROTOR_FLOW}')
    force_label = 'Illustrative H/Y forces' if hy_mode == 'illustrative' else 'NASA H/Y forces'
    if not evaluated or hy_mode == 'a31-reference' or row.get('body_velocity_reason') == BODY_VELOCITY_SKIP_REASON:
        print(f'{force_label} — NOT EVALUATED')
    else:
        force_keys = [f'{side}_nasa_rotor_{axis}_n' for side in ('left', 'right') for axis in ('h', 'y')]
        calculated = [row[f'{key}_status'] for key in force_keys if row.get(key) is not None]
        status = 'CALCULATED' if len(calculated) == 4 else 'PARTIAL' if calculated else 'UNAVAILABLE'
        basis = ' | ILLUSTRATIVE / UNVALIDATED' if hy_mode == 'illustrative' and calculated else ''
        print(f'{force_label} — {status} ({len(calculated)} of 4 calculated){basis}')
        if hy_mode == 'illustrative':
            groups = {}
            for side in ('left', 'right'):
                if (row.get(f'{side}_rotor_t_n') is not None
                        and row.get(f'{side}_rotor_t_source', '').startswith('Held Phase 1 axial thrust')):
                    print(f"  {side.title()} axial T = {row[f'{side}_rotor_t_n']:.6g} N | held from Phase 1")
                assumed = []
                for field in ILLUSTRATIVE_HY_DEFAULTS:
                    audit_field = 'h_lambda_coefficient' if field == 'h_inflow_c1_per_rotor' else field
                    key = f'{side}_in_plane_{audit_field}'
                    if row.get(f'{key}_source') == ILLUSTRATIVE_HY_SOURCE:
                        units = row[f'{key}_units']
                        assumed.append(f'{field} = {row[key]:g} {units if units != "1" else "(dimensionless)"}')
                if assumed:
                    groups.setdefault(tuple(assumed), []).append(side.title())
            for assumed, sides in groups.items():
                print(f'  {" and ".join(sides)} defaults used — ' + ', '.join(assumed))
        elif any(map(illustrative_rotor_status, calculated)):
            print('  • Includes illustrative loads')
    if evaluated and 'rotor_radius_m' in row and hy_mode != 'a31-reference':
        print_report_table(('Rotor', 'H-bar (N)', 'Y-bar (N)', 'H (N)', 'H status', 'Y (N)', 'Y status',
                            'C_RF', 'C_RF status'), [
            (side.title(), report_cell(row.get(f'{side}_rotor_h_bar_n')), report_cell(row.get(f'{side}_rotor_y_bar_n')),
             report_cell(row.get(f'{side}_rotor_h_n')), row.get(f'{side}_rotor_h_status', ''),
             report_cell(row.get(f'{side}_rotor_y_n')), row.get(f'{side}_rotor_y_status', ''),
             report_cell(row.get(f'c_rf_{side}')), row.get(f'{side}_force_coefficient_status', ''))
            for side in ('left', 'right')])
    if hy_mode == 'a31-reference':
        time = row['phase2_time_s']
        print('\nA-31 REFERENCE DISPLAY' + (f' | Phase 2 t = {time:g} s' if time is not None else ''))
        XV15_TRIM_BENCHMARK['report_a31_hy_reference'](row)
    report_hy_reference(transition, row)

    report_tip_mach(row, evaluated=bool(evaluated), stop_reason=transition['first_blocker'] or transition['reason'])

    report_coefficient_lookup(transition, polar)
    print('See the wide audit for per-step sources and blockers. Use --verbose for the detailed terminal report.')


def report_run_inputs(aircraft, environment, takeoff, phase1_s, phase2_s, dt, end_angles,
                      *, rotor_input_mode='spatial', conversion_duration_s=None):
    model = takeoff['rotor_model']
    illustrative = any('ILLUSTRATIVE' in (takeoff[side].get('source_status') or
                                          takeoff[side].get('calibration_status') or '')
                       for side in ('left', 'right'))
    print('\nRUN SUMMARY')
    print('Scenario: XV-15 helicopter-mode vertical takeoff and nacelle transition.')
    print('Initial state: on the ground, stationary, level, facing north.')
    print(f'Model: {model}')
    if illustrative:
        print('Run type: ILLUSTRATIVE — MATHEMATICAL TEST ONLY; experimental validation: NOT VALIDATED')
    else:
        print('Run type: educational aircraft model; experimental validation: NOT VALIDATED')
    conversion_duration = '' if conversion_duration_s is None else f'Conversion {conversion_duration_s:g} s | '
    phase2_label = 'Phase 2' if conversion_duration_s is None else 'Phase 2 forward flight'
    print(f'Requested duration: Phase 1 {phase1_s:g} s | {conversion_duration}{phase2_label} {phase2_s:g} s | timestep {dt:g} s')
    if rotor_input_mode is not None:
        modes = {'skipped': 'UNAVAILABLE — ' + BODY_VELOCITY_SKIP_REASON,
                 'illustrative': 'ILLUSTRATIVE / UNVALIDATED with H = Y = 0 assumed',
                 'spatial': 'body-axis ambient wind with per-rotor H and Y required for C_RF'}
        mode = modes.get(rotor_input_mode, modes['spatial'])
        print(f'Phase 2 rotor-flow mode — {mode}')
        print(f'Accepted XML operating speed for both rotors — {format_quantity(aircraft.hover_rotor_rpm, "rpm", places=0)}')
        print(f'  rotor.xml: {HOVER_RPM_XML_PATH}')

    print('\nRUN INPUTS')
    print(f'Air-density input: {environment.air_density:g} kg/m³ (supplied for this run; held constant)')
    print(f'Wind: {environment.windspeed:g} m/s FROM {environment.winddirection:g}° clockwise from north')
    print(f'Temperature: {environment.temperature:g} °C')
    print(f'Ground elevation (MSL): {environment.altitude:.2f} m (display only)')
    print(f'Design gross (XML): {format_quantity(aircraft.design_gross, "lb")}')
    print(f'Wing area / incidence (XML): {format_quantity(aircraft.wing_area_m2, "m²")} / '
          f'{format_quantity(aircraft.wing_incidence_deg, "°")}')
    print(f'Phase 1 nacelle direction: {format_quantity(aircraft.nacelle_angle_deg, "°")} each (0° forward, 90° up; not blade pitch)')
    target_stage = 'Phase 2' if conversion_duration_s is None else 'Conversion'
    print(f'{target_stage} nacelle targets (left/right): {end_angles[0]:g}° / {end_angles[1]:g}° (linear ramps)')
    if model == 'prototype-collective':
        for side in ('left', 'right'):
            rotor = takeoff[side]
            pitch = rotor.get('theta_deg')
            ct = rotor.get('thrust_coefficient')
            print(f'{side} collective-pitch input: {format_quantity(pitch, "deg", places=1)} (blade pitch); '
                  f'CT = {ct if ct is not None else "UNAVAILABLE"}')
    elif model == 'prototype-fixed-ct':
        print(PROTOTYPE_LABEL)
        ct = takeoff['left']['inputs']['thrust_coefficient']
        print(f'Fixed CT: {ct if ct is not None else "UNAVAILABLE"}; blade collective-pitch input is not used by this model.')


@dataclass(frozen=True)
class FlightState(AircraftState):
    """Runway-relative NED position, body attitude, and body rates in SI."""

    north_m: float = 0.0
    east_m: float = 0.0
    body_rates_rad_s: tuple = (0.0, 0.0, 0.0)


FLIGHT_PHASES = (('Phase 1', DEFAULT_TAKEOFF_DURATION_S),
                 ('Conversion', DEFAULT_CONVERSION_DURATION_S),
                 ('Phase 2', DEFAULT_FORWARD_FLIGHT_DURATION_S))
FLIGHT_THRUST_SOURCE = 'ASSUMED speed feedback about the selected prototype CT at fixed rotor RPM'
FLIGHT_ATTITUDE_SOURCE = ('ASSUMED attitude controller with axial-moment compensation and diagonal inertia '
                          'interpolated between the historical inertia.xml endpoints')
FLIGHT_HEADING_SOURCE = 'ASSUMED heading control about the selected initial heading or explicit heading target'
FLIGHT_HUB_SOURCE = ('NASA CR-166535 pp. 21 and 28, GTRSIM shaft pivot and 13,000 lb hover CG. '
                     'CR-166536 p. B-16 mast length. ASSUMED fixed centerline CG and runway waterline zero.')
FLIGHT_LOAD_LIMITS = ('ASSUMED reduced load model. Omits complete fuselage, tail, rotor hub couples, '
                      'gear aerodynamics and vibration. Ground contact uses a flat runway and a point clearance. '
                      'Runway rolling and taxiing are outside the model.')
FLIGHT_ANIMATION_NOTE = 'ASSUMED thrust and attitude control · H/Y from equations with assumed operating inputs'
FLIGHT_RPM_SOURCE = f'rotor.xml: {HOVER_RPM_XML_PATH}'
FLIGHT_CT_SOURCE = 'rotor.xml: proprotor_and_drive_system/prototype_thrust_model/thrust_coefficient'


@dataclass(frozen=True)
class FlightConfiguration:
    mass_kg: float
    rotor_rpm: float
    rotor_ct: float
    nacelle_start_deg: float
    nacelle_end_deg: float = 0.0
    phase_durations_s: tuple = tuple(duration for _, duration in FLIGHT_PHASES)
    rpm_source: str = FLIGHT_RPM_SOURCE
    ct_source: str = FLIGHT_CT_SOURCE
    heading_target_deg: float | None = None
    ct_status: str = 'ASSUMED'
    ct_reason: str = ''

    @classmethod
    def from_aircraft(cls, aircraft):
        return cls(takeoff_mass_kg(aircraft.design_gross), aircraft.hover_rotor_rpm,
                   aircraft.prototype_thrust_coefficient, aircraft.nacelle_angle_deg)


def flight_inertia_endpoints():
    """Load historical aircraft CG inertias in kg m² for the test controller."""
    table = ET.parse(DATA_DIR / 'inertia.xml').getroot()
    slug_ft2_to_kg_m2 = 14.59390294 * .3048**2
    return tuple(
        tuple(float(table.findtext(f".//endpoint[@nacelle_angle_deg='{angle}']/I_{axis}")) * slug_ft2_to_kg_m2
              for axis in ('xx', 'yy', 'zz'))
        for angle in (90, 0)
    )


def bounded(value, lower, upper):
    return max(lower, min(upper, value))


def cross_product(first, second):
    x, y, z = first
    u, v, w = second
    return y * w - z * v, z * u - x * w, x * v - y * u


def flight_loads(state, aircraft, environment, polar, nacelle, config, nominal_thrust, blade, geometry, inertias):
    """Evaluate forces and moments from the same state used to draw the frame."""
    mass = config.mass_kg
    mast_deg = 90 - nacelle
    beta, cant = map(math.radians, (mast_deg, XV15_LATERAL_MAST_TILT_DEG))
    sin_beta, cos_beta = math.sin(beta), 0.0 if mast_deg == 90 else math.cos(beta)
    mast_axes = {side: xv15_mast_axes_body(sign, sin_beta, cos_beta, math.sin(cant), math.cos(cant))
                 for side, sign in (('left', -1), ('right', 1))}
    rotation = world_to_body_matrix(state)
    body_to_world = tuple(zip(*rotation))
    wind = wind_velocity_ned(environment.windspeed, environment.winddirection)
    air = tuple(ground - local_wind for ground, local_wind in zip(state.ground_velocity_ned, wind))
    body = transform(rotation, air)
    airspeed = math.hypot(*air)
    mach = airspeed / speed_of_sound_mps(environment.temperature)
    north, east, down = state.ground_velocity_ned
    up = -down

    # Test controls blend rotor-borne climb (5 m/s target) into forward flight
    # (55 m/s target along the commanded heading), with a bounded pitch response.
    heading_target = math.radians(config.heading_target_deg)
    commanded_forward_airspeed = air[0] * math.cos(heading_target) + air[1] * math.sin(heading_target)
    forward_target = 55.0
    conversion_share = sin_beta**2 * bounded(commanded_forward_airspeed / forward_target, 0, 1)**3
    hover = bounded(nominal_thrust + .5 * mass * .45 * (5 - up), .7 * nominal_thrust, 1.3 * nominal_thrust)
    forward = .5 * mass * bounded(.35 * (forward_target - commanded_forward_airspeed), 0, 4.5)
    thrust = (1 - conversion_share) * hover + conversion_share * forward
    target_pitch = sin_beta * math.radians(bounded(7 - 2.5 * up, -8, 20))

    lx, ly, lz = geometry.lever_terms_m(beta, cant)
    arms = {'left': (lx, -ly, -lz), 'right': (lx, ly, -lz)}
    cg_height = state.height_agl_m + geometry.cg_datum_m[2]
    hub_heights = {side: cg_height - transform(body_to_world, arm)[2] for side, arm in arms.items()}
    operating_points = {
        side: XV15RotorOperatingPoint(
            rpm=config.rotor_rpm, t_n=thrust,
            rpm_status=HELD_HOVER_RPM_STATUS if config.rpm_source == FLIGHT_RPM_SOURCE else 'SUPPLIED / HELD FIXED',
            rpm_source=config.rpm_source,
            t_source=f'{FLIGHT_THRUST_SOURCE} | {config.ct_source}', t_status='ASSUMED / CALCULATED',
            in_plane_state=replace(blade, hub_height_agl_m=hub_heights[side]))
        for side in mast_axes}
    inputs = XV15RotorInputs(
        source='Integrated air-relative state and body rates',
        body_velocity_mps=body, body_rates_rad_s=state.body_rates_rad_s,
        lateral_mast_tilt_deg=XV15_LATERAL_MAST_TILT_DEG, lateral_mast_tilt_source=XV15_MAST_TILT_SOURCE,
        left=operating_points['left'], right=operating_points['right'],
        left_hub_offset_body_m=arms['left'], right_hub_offset_body_m=arms['right'],
        left_hub_offset_source=FLIGHT_HUB_SOURCE, right_hub_offset_source=FLIGHT_HUB_SOURCE,
        illustrative_hub_offsets=True)
    rotor_flow, row, _ = calculate_xv15_rotor_flow(
        inputs, aircraft, mast_deg, math.degrees(state.pitch), air[0], -air[2], environment.air_density,
        temperature_c=environment.temperature, cg_airspeed_mps=airspeed, in_plane_mode='illustrative')
    wing = integrated_wing_loads(polar, body, environment.air_density, mast_deg, mach, rotor_flow)
    row.update(wing)

    body_forces, rotor_moments, axial_moments = [], [], []
    for side, (u_axis, v_axis, w_axis) in mast_axes.items():
        h = row[f'{side}_rotor_h_n']
        y = row[f'{side}_rotor_y_n']
        if h is None or y is None:
            row[f'{side}_hy_integration_status'] = 'PARTIAL / unavailable H/Y component omitted'
        else:
            row[f'{side}_hy_integration_status'] = 'CALCULATED / ASSUMED INPUTS'
        thrust_axis = tuple(-value for value in w_axis)
        h_axis = tuple(-value for value in u_axis)
        axial = tuple(thrust * value for value in thrust_axis)
        total = tuple(t + (h or 0.0) * u + (y or 0.0) * v for t, u, v in zip(axial, h_axis, v_axis))
        body_forces.append(total)
        axial_moments.append(cross_product(arms[side], axial))
        rotor_moments.append(cross_product(arms[side], total))
        row.update({
            f'{side}_thrust_n': thrust,
            f'{side}_thrust_body_n': axial,
            f'{side}_mast_axis_body': thrust_axis,
            f'{side}_mast_force_axes_body': (h_axis, v_axis, thrust_axis),
            f'{side}_hub_height_agl_m': hub_heights[side],
        })

    force_body = tuple(map(sum, zip(*body_forces, wing['wing_force_body_n'])))
    aero_moment = tuple(map(sum, zip(*rotor_moments, wing['wing_pitch_moment_body_nm'])))
    axial_moment = tuple(map(sum, zip(*axial_moments)))
    inertia = tuple(start + mast_deg / 90 * (end - start) for start, end in zip(*inertias))
    rates = state.body_rates_rad_s
    errors = (-state.roll, target_pitch - state.pitch, -math.remainder(state.yaw - heading_target, math.tau))
    # PD feedback applies a bounded torque. Wing and H/Y moments continue
    # to act on the aircraft, alongside the torque of the test controller.
    control_moment = tuple(
        bounded(i * (9 * error - 5.4 * rate) - axial, -3 * i, 3 * i)
        for i, error, rate, axial in zip(inertia, errors, rates, axial_moment))
    total_moment = tuple(aero + control for aero, control in zip(aero_moment, control_moment))
    rate_coupling = cross_product(rates, tuple(i * rate for i, rate in zip(inertia, rates)))
    angular_accel = tuple((moment - coupling) / i
                          for moment, coupling, i in zip(total_moment, rate_coupling, inertia))
    fx, fy, fz = transform(body_to_world, force_body)
    weight = mass * G
    acceleration = fx / mass, fy / mass, fz / mass + G
    ground_support = mass * max(0.0, acceleration[2]) if state.height_agl_m == 0 and down == 0 else 0.0
    row.update(
        integrated=True, trajectory_status='INTEGRATED / ASSUMED SOFTWARE-TEST CONTROLS',
        level_to_body=rotation, wing_force_basis='body',
        height_agl_m=state.height_agl_m, forward_distance_m=state.north_m, lateral_distance_m=state.east_m,
        ground_elevation_msl_m=environment.ground_elevation_msl_m,
        altitude_msl_m=environment.altitude_msl_m(state.height_agl_m),
        north_distance_m=state.north_m, east_distance_m=state.east_m,
        forward_velocity_mps=north, lateral_velocity_mps=east, vertical_velocity_mps=up,
        north_velocity_mps=north, east_velocity_mps=east, down_velocity_mps=down,
        roll_attitude_deg=math.degrees(state.roll), pitch_attitude_deg=math.degrees(state.pitch),
        heading_deg=math.degrees(state.yaw) % 360, heading_target_deg=config.heading_target_deg,
        heading_target_source=FLIGHT_HEADING_SOURCE, commanded_forward_airspeed_mps=commanded_forward_airspeed,
        body_p_rad_s=rates[0], body_q_rad_s=rates[1], body_r_rad_s=rates[2],
        left_nacelle_deg=nacelle, right_nacelle_deg=nacelle,
        mass_kg=mass, aircraft_weight_n=weight, ground_support_n=ground_support, airspeed_mps=airspeed, mach=mach,
        rotor_baseline_ct=config.rotor_ct, rotor_baseline_ct_status=config.ct_status,
        rotor_baseline_ct_source=config.ct_source, rotor_baseline_ct_reason=config.ct_reason,
        rotor_baseline_thrust_n=nominal_thrust,
        air_density_kg_m3=environment.air_density, temperature_c=environment.temperature,
        air_density_status=environment.input_statuses.get('air_density', 'PROVIDED'),
        wind_speed_mps=environment.windspeed, wind_from_deg=environment.winddirection,
        wind_north_mps=wind[0], wind_east_mps=wind[1], wind_down_mps=wind[2],
        air_forward_mps=air[0], air_lateral_mps=air[1], air_down_mps=air[2],
        air_north_mps=air[0], air_east_mps=air[1],
        body_u_mps=body[0], body_v_mps=body[1], body_w_mps=body[2],
        total_body_fx_n=force_body[0], total_body_fy_n=force_body[1], total_body_fz_n=force_body[2],
        attitude_response_status='INTEGRATED / ASSUMED CONTROLS AND INERTIA',
        attitude_response_source=FLIGHT_ATTITUDE_SOURCE, control_moment_body_nm=control_moment,
        pitch_target_deg=math.degrees(target_pitch), total_body_roll_moment_nm=total_moment[0],
        total_body_pitch_moment_nm=total_moment[1], total_body_yaw_moment_nm=total_moment[2],
        net_forward_n=fx, net_right_n=fy, net_up_n=-fz - weight,
        forward_acceleration_mps2=acceleration[0], lateral_acceleration_mps2=acceleration[1],
        vertical_acceleration_mps2=-acceleration[2], excluded_loads=FLIGHT_LOAD_LIMITS)
    return row, acceleration, angular_accel


def advance_flight(state, acceleration, angular_accel, step):
    """Hold loads over a short step and locate the first descending runway contact."""
    down = state.ground_velocity_ned[2]
    height = state.height_agl_m
    az = acceleration[2]
    if height == 0 and down == 0 and az >= 0:
        return state, step, False  # Static support before liftoff.
    if height == 0 and down > 0:
        return state, 0.0, True

    impact = False
    discriminant = down**2 + 2 * az * height
    if height > 0 and discriminant >= 0:
        descending_speed = math.sqrt(discriminant)
        if down + descending_speed > 0:
            contact = 2 * height / (down + descending_speed)
            if contact <= step:
                step, impact = contact, True
    elif height == 0 and down < 0 and az > 0:
        contact = -2 * down / az
        if contact <= step:
            step, impact = contact, True
    rates = tuple(rate + step * accel for rate, accel in zip(state.body_rates_rad_s, angular_accel))
    p, q, r = tuple((old + new) / 2 for old, new in zip(state.body_rates_rad_s, rates))
    sr, cr = math.sin(state.roll), math.cos(state.roll)
    cp = math.cos(state.pitch)
    if cp < .15 or math.hypot(p, q, r) * step > .25:
        raise ValueError('Attitude is outside the stable Euler integration range')

    yaw_rate = (q * sr + r * cr) / cp
    roll_rate = p + math.sin(state.pitch) * yaw_rate
    pitch_rate = q * cr - r * sr
    velocities = tuple(v + a * step for v, a in zip(state.ground_velocity_ned, acceleration))
    deltas = tuple(.5 * (v + end) * step for v, end in zip(state.ground_velocity_ned, velocities))
    next_state = FlightState(
        ground_velocity_ned=velocities, roll=state.roll + roll_rate * step, pitch=state.pitch + pitch_rate * step,
        yaw=state.yaw + yaw_rate * step, height_agl_m=0.0 if impact else height - deltas[2],
        north_m=state.north_m + deltas[0], east_m=state.east_m + deltas[1], body_rates_rad_s=rates)
    if next_state.height_agl_m < 0 or not all(map(math.isfinite, (
            next_state.height_agl_m, next_state.north_m, next_state.east_m,
            next_state.roll, next_state.pitch, next_state.yaw, *velocities, *rates))):
        raise ValueError('Non-finite or invalid state from flight integration')
    return next_state, step, impact


def flight_timing(timestep_s, phase_durations_s):
    if rotor_input_number(timestep_s) is None or not .01 <= timestep_s <= .1:
        raise ValueError('Timestep must be within 0.01–0.1 s')
    phases = tuple((phase, duration) for (phase, _), duration in zip(FLIGHT_PHASES, phase_durations_s, strict=True))
    if any(rotor_input_number(duration, positive=True) is None for _, duration in phases):
        raise ValueError('All phase durations must be positive')
    total_duration = sum(duration for _, duration in phases)
    if not math.isfinite(total_duration):
        raise ValueError('Total simulation duration must be finite')
    elapsed = 0.0
    for _, duration in phases:
        end = elapsed + duration
        if end <= elapsed or end + timestep_s == end:
            raise ValueError('The phase durations and timestep must be distinguishable in elapsed simulation time')
        elapsed = end
    return phases, total_duration


def simulate_flight(aircraft, environment, polar, timestep_s=.1, *, initial=FlightState(), config=None):
    """Integrate illustrative motion through three phases with a prescribed nacelle schedule."""
    config = config if config is not None else FlightConfiguration.from_aircraft(aircraft)
    phases, total_duration = flight_timing(timestep_s, config.phase_durations_s)
    if len(initial.ground_velocity_ned) != 3 or len(initial.body_rates_rad_s) != 3:
        raise ValueError('Initial state requires three ground-velocity components and three body rates')
    if any(rotor_input_number(value) is None for value in (
            initial.height_agl_m, initial.north_m, initial.east_m,
            initial.roll, initial.pitch, initial.yaw, *initial.ground_velocity_ned,
            *initial.body_rates_rad_s)) or initial.height_agl_m < 0:
        raise ValueError('Initial state must be finite with nonnegative runway clearance')
    if math.cos(initial.pitch) < .15:
        raise ValueError('Starting pitch is outside the stable Euler integration range')
    initial_heading = math.degrees(initial.yaw % math.tau)
    heading = initial_heading if config.heading_target_deg is None else config.heading_target_deg
    if rotor_input_number(heading) is None:
        raise ValueError('Heading target must be finite')
    config = replace(config, heading_target_deg=heading % 360)
    if any(rotor_input_number(value, positive=True) is None for value in (config.mass_kg, config.rotor_rpm)):
        raise ValueError('Flight mass and rotor RPM must be positive')
    if rotor_input_number(config.rotor_ct) is None or config.rotor_ct < 0:
        raise ValueError('Prototype rotor CT must be finite and nonnegative')
    rotor = calculate_fixed_ct_proprotor('left', aircraft, environment, ct_override=config.rotor_ct,
                                         rpm_override=config.rotor_rpm)
    blade = xv15_gtrs_blade_inputs(aircraft)
    if rotor['value'] is None:
        raise ValueError(rotor['reason'])
    if blade is None:
        blade = XV15InPlaneState(assumptions='ASSUMED H/Y inputs for unmatched rotor geometry')
    geometry = XV15RotorHubGeometry(*XV15_HY_BLADE['xv15_hub_geometry_inputs']())
    inertias = flight_inertia_endpoints()
    start_angle, end_angle = config.nacelle_start_deg, config.nacelle_end_deg
    validate_transition_angle(start_angle)
    validate_transition_angle(end_angle)

    rows = []
    state = initial
    elapsed = 0.0
    phase_elapsed = dict.fromkeys((phase for phase, _ in phases), 0.0)
    stop_reason = ''
    for phase, duration in phases:
        time, step_index = 0.0, 0
        while True:
            if phase == 'Conversion':
                nacelle, _ = nacelle_angles_at_time((start_angle, start_angle), (end_angle, end_angle), time, duration)
            else:
                nacelle = start_angle if phase == 'Phase 1' else end_angle
            row, acceleration, angular_accel = flight_loads(
                state, aircraft, environment, polar, nacelle, config, rotor['value'], blade, geometry, inertias)
            phase_elapsed[phase] = time
            row.update(phase=phase, phase_time_s=time, simulation_time_s=sum(phase_elapsed.values()),
                       conversion_time_s=time if phase == 'Conversion' else None,
                       phase2_time_s=time if phase == 'Phase 2' else None,
                       nacelle_schedule_status='PRESCRIBED LINEAR COMMAND' if phase == 'Conversion' else 'HELD')
            rows.append(row)
            if stop_reason or time == duration:
                break
            step_index += 1
            next_time = min(step_index * timestep_s, duration)
            try:
                state, step, impact = advance_flight(state, acceleration, angular_accel, next_time - time)
            except ValueError as exc:
                stop_reason = str(exc)
                break
            row['state_update_dt_s'] = step
            time = time + step if impact else next_time
            if impact:
                stop_reason = f'Runway contact at {elapsed + time:.3f} s with downward speed {state.ground_velocity_ned[2]:.2f} m/s'
        if not stop_reason and phase == 'Phase 1' and state.height_agl_m == 0:
            stop_reason = 'Aircraft did not lift off during Phase 1'
        if stop_reason:
            break
        elapsed += duration

    return dict(frames=tuple(rows), integrated=True, phase_durations=dict(phases), phase_elapsed=phase_elapsed,
                total_duration_s=total_duration, simulated_duration_s=sum(phase_elapsed.values()),
                transition_status='STOPPED' if stop_reason else 'COMPLETED', transition_reason=stop_reason,
                animation_note=FLIGHT_ANIMATION_NOTE,
                wind_speed_mps=environment.windspeed, wind_from_deg=environment.winddirection,
                wind_velocity_ned_mps=wind_velocity_ned(environment.windspeed, environment.winddirection),
                ground_elevation_msl_m=environment.ground_elevation_msl_m,
                assumptions=(FLIGHT_THRUST_SOURCE, FLIGHT_ATTITUDE_SOURCE, FLIGHT_HEADING_SOURCE, FLIGHT_LOAD_LIMITS))


@dataclass(frozen=True)
class RunInput:
    key: str
    label: str
    units: str
    default: object
    parse: Callable[[str], object]
    group: str
    source: str = 'TMPE scenario default'
    status: str = 'DEFAULT'
    reason: str = ''
    phase: str = 'All phases'

    @property
    def option(self):
        return '--' + self.key.replace('_', '-')

    def parse_cli(self, text):
        try:
            return self.parse(text)
        except ValueError as exc:
            raise argparse.ArgumentTypeError(str(exc)) from exc


def scenario_number(text, minimum=None, maximum=None, *, positive=False):
    try:
        value = float(text)
    except ValueError as exc:
        raise ValueError('Enter a number') from exc
    if not math.isfinite(value):
        raise ValueError('Enter a finite number')
    if positive and value <= 0:
        raise ValueError('Enter a value greater than zero')
    if (minimum is not None and value < minimum) or (maximum is not None and value > maximum):
        bounds = (f'{minimum:g} to {maximum:g}' if minimum is not None and maximum is not None
                  else f'at least {minimum:g}' if minimum is not None else f'at most {maximum:g}')
        raise ValueError(f'Enter a value {bounds}')
    return value


def scenario_temperature(text):
    temperature = scenario_number(text)
    if speed_of_sound_mps(temperature) is None:
        raise ValueError('Enter a temperature in °C above absolute zero with a finite speed of sound')
    return temperature


def scenario_duration(text):
    duration = scenario_number(text, positive=True)
    if duration + .1 == duration:
        raise ValueError('Duration is too large for the supported integration timestep')
    return duration


def scenario_triplet(text):
    text = text.replace(',', ':')
    parts = text.split(':') if ':' in text else text.split()
    if len(parts) != 3:
        raise ValueError('Enter three numbers separated by colons, commas, or spaces')
    return tuple(map(scenario_number, parts))


def scenario_position(text):
    position = scenario_triplet(text)
    if position[2] < 0:
        raise ValueError('Starting height AGL must be nonnegative')
    return position


def scenario_bearing(text):
    return scenario_number(text, minimum=0, maximum=360)


def scenario_pitch(text):
    pitch = scenario_number(text)
    if math.cos(math.radians(pitch)) < .15 or not -90 < pitch < 90:
        raise ValueError('Starting pitch is outside the stable Euler integration range')
    return pitch


def scenario_attitude(text):
    roll, pitch, heading = scenario_triplet(text)
    return roll, scenario_pitch(pitch), scenario_bearing(heading)


def scenario_flaps(text):
    pairs = {'0:0': (0.0, 0.0), '20:12.5': (20.0, 12.5), '40:25': (40.0, 25.0), '75:47': (75.0, 47.0)}
    try:
        return pairs[text.strip()]
    except KeyError as exc:
        raise ValueError('Enter 0:0, 20:12.5, 40:25, or 75:47') from exc


def scenario_choice(text, choices):
    value = text.strip().lower()
    if value not in choices:
        raise ValueError(f"Choose {' or '.join(choices)}")
    return value


def scenario_inputs(aircraft):
    defaults = FlightConfiguration.from_aircraft(aircraft)
    positive = partial(scenario_number, positive=True)
    angle = partial(scenario_number, minimum=0, maximum=90)
    weather, initial, controls, timing = 'Weather', 'Initial state', 'Aircraft and controls', 'Timing'
    zero = (0.0, 0.0, 0.0)
    return (
        RunInput('air_density', 'Air density', 'kg/m³', 1.225, positive, weather,
                 reason='Constant manual density. The default is approximately standard sea-level air.'),
        RunInput('temperature', 'Air temperature', '°C', 15.0, scenario_temperature, weather,
                 reason='Sets the speed of sound used in Mach number calculations.'),
        RunInput('wind_speed', 'Wind speed', 'm/s', 0.0, partial(scenario_number, minimum=0), weather),
        RunInput('wind_from', 'Wind bearing (from, clockwise from north)', '°', 0.0, scenario_bearing, weather,
                 reason='0° north, 90° east, 180° south, 270° west, and 360° north'),
        RunInput('start_position', 'Initial position (north / east / AGL)', 'm', zero, scenario_position, initial,
                 phase='Phase 1'),
        RunInput('start_velocity', 'Initial velocity (north / east / up)', 'm/s', zero, scenario_triplet, initial,
                 reason='Geographic ground-relative components. Up is positive.', phase='Phase 1'),
        RunInput('start_attitude', 'Initial attitude (roll / pitch / heading)', '°', zero, scenario_attitude, initial,
                 reason='Right wing down, nose up, heading clockwise from true north.', phase='Phase 1'),
        RunInput('start_rates', 'Initial body rates (p / q / r)', '°/s', zero, scenario_triplet, initial,
                 reason='Rates about the aircraft body roll, pitch and yaw axes.', phase='Phase 1'),
        RunInput('mass_kg', 'Aircraft mass', 'kg', defaults.mass_kg, positive, controls,
                 'mass.xml design gross, converted from lb', 'XML DEFAULT', reason='Held constant through the run'),
        RunInput('rotor_rpm', 'Rotor RPM (both rotors)', 'rpm', defaults.rotor_rpm, positive, controls,
                 FLIGHT_RPM_SOURCE, 'XML DEFAULT', reason='Held constant through the run'),
        RunInput('rotor_ct', 'Rotor baseline CT', '1', defaults.rotor_ct, partial(scenario_number, minimum=0), controls,
                 FLIGHT_CT_SOURCE, 'ASSUMED DEFAULT', reason='Prototype axial-thrust reference for speed feedback'),
        RunInput('nacelle_start', 'Phase 1 nacelle angle', '°', defaults.nacelle_start_deg, angle, controls,
                 'aircraft.xml helicopter configuration', 'XML DEFAULT',
                 reason='0° forward and 90° up. Both nacelles held through Phase 1.', phase='Phase 1 / Conversion'),
        RunInput('nacelle_end', 'Phase 2 nacelle angle', '°', defaults.nacelle_end_deg, angle, controls,
                 reason='0° forward and 90° up. Both nacelles ramp to this angle, then hold.',
                 phase='Conversion / Phase 2'),
        RunInput('transition_flaps', 'Flap / flaperon', '°', (40.0, 25.0), scenario_flaps, controls,
                 reason='Appendix B pairs 0:0, 20:12.5, 40:25, or 75:47, held through all phases'),
        RunInput('phase1_duration', 'Phase 1 duration', 's', DEFAULT_TAKEOFF_DURATION_S, scenario_duration,
                 timing, reason='Helicopter-mode phase.', phase='Phase 1'),
        RunInput('conversion_duration', 'Transition duration', 's', DEFAULT_CONVERSION_DURATION_S, scenario_duration,
                 timing, reason='Nacelle conversion phase.', phase='Conversion'),
        RunInput('phase2_duration', 'Phase 2 duration', 's', DEFAULT_FORWARD_FLIGHT_DURATION_S, scenario_duration,
                 timing, reason='Forward-flight phase.', phase='Phase 2'),
        RunInput('dt', 'Integration timestep', 's', .1, partial(scenario_number, minimum=.01, maximum=.1), timing,
                 reason='0.01–0.1 s. The final step stops at each phase boundary.'),
        RunInput('ground_elevation', 'Ground elevation MSL', 'm', 0.0, scenario_number, weather,
                 reason='Aircraft altitude MSL is ground elevation MSL plus height AGL.'),
        RunInput('physics_mode', 'Physics mode', '', 'illustrative',
                 partial(scenario_choice, choices=('illustrative', 'strict')), controls,
                 reason='Illustrative integrates motion with test controls. Strict reports unavailable loads and uses a prescribed nacelle schedule.'),
        RunInput('pitch_mode', 'Phase 2 diagnostic pitch method', '', 'user',
                 partial(scenario_choice, choices=('user', 'nasa-trim')), controls,
                 reason='Choose user for prescribed pitch or nasa-trim for steady, level conditions within the reference chart.',
                 phase='Phase 2'),
        RunInput('aero_polar', 'External aerodynamic polar CSV path', '', None, Path, controls,
                 reason='Strict Phase 2 diagnostic polar with alpha_deg, cl and cd columns.', phase='Phase 2'),
        RunInput('rotor_model', 'Rotor baseline model', '', 'fixed-ct',
                 partial(scenario_choice, choices=('fixed-ct', 'collective')), controls,
                 reason='Choose fixed-ct or collective for the illustrative axial-thrust baseline.'),
        RunInput('collective_pitch', 'Blade collective pitch (both rotors)', '°', None, scenario_number, controls,
                 reason='Required for the collective model and evaluated within its configured bounds.'),
        RunInput('collective_config', 'Collective model JSON path', '', None, Path, controls,
                 reason='Collective calibration or an explicitly selected illustrative fixture. The stock model is uncalibrated.'),
    )


SCENARIO_COMPONENTS = {
    'start_position': (
        ('Initial north position', scenario_number, 'Geographic offset north of the runway origin.'),
        ('Initial east position', scenario_number, 'Geographic offset east of the runway origin.'),
        ('Initial height AGL', partial(scenario_number, minimum=0), 'Height above the runway.'),
    ),
    'start_attitude': (
        ('Initial roll', scenario_number, 'Longitudinal-axis rotation. Positive lowers the right wing. Negative raises it.'),
        ('Initial pitch', scenario_pitch, 'Positive is nose-up.'),
        ('Initial heading', scenario_bearing, 'Clockwise from geographic north. 360° equals 0°.'),
    ),
    'start_velocity': (
        ('Initial north ground velocity', scenario_number, 'Positive is northward.'),
        ('Initial east ground velocity', scenario_number, 'Positive is eastward.'),
        ('Initial vertical ground velocity', scenario_number, 'Positive is upward.'),
    ),
}
SCENARIO_TIMING_KEYS = ('phase1_duration', 'conversion_duration', 'phase2_duration')
SCENARIO_ADVANCED_KEYS = ('physics_mode', 'start_position', 'start_velocity', 'start_rates', 'mass_kg', 'rotor_rpm',
                          'nacelle_start', 'nacelle_end', 'transition_flaps', 'rotor_model', 'rotor_ct',
                          'collective_pitch', 'collective_config', 'pitch_mode', 'aero_polar')
SCENARIO_NEW_KEYS = ('ground_elevation', 'physics_mode', 'pitch_mode', 'aero_polar',
                     'rotor_model', 'collective_pitch', 'collective_config')
INTERACTIVE_SCENARIO = 'Interactive scenario review'


def ask_run_choice(prompt, *, default, eof_default=True):
    while True:
        try:
            answer = input(f'{prompt} ').strip().lower()
        except EOFError:
            if eof_default:
                return default
            raise
        if not answer:
            return default
        if answer in ('y', 'yes', 'n', 'no'):
            return answer in ('y', 'yes')
        print('Enter Y or N.')


def select_simulation_mode():
    print('\nTMPE — TILTROTOR MODELING PHYSICS ENGINE')
    print('\n[1] Custom Flight Simulation\n[2] Custom Experimental Validation\n[3] Exit')
    choices = {'1': 'custom', '2': 'experimental', '3': None}
    try:
        while True:
            answer = input('Simulation mode [1] ').strip() or '1'
            if answer in choices:
                return choices[answer]
            print('Choose a mode from 1 to 3.')
    except (EOFError, KeyboardInterrupt):
        return None


def read_run_input(setting, current, *, legacy=False):
    if isinstance(current, tuple):
        display = ':'.join(f'{value:.12g}' for value in current)
    elif isinstance(current, (int, float)):
        display = f'{current:.12g}'
    else:
        display = str(current) if current is not None else 'none'
    unit = f' ({setting.units})' if setting.units else ''
    if setting.reason and not legacy:
        print(setting.reason)
    while True:
        try:
            answer = input(f'{setting.label}{unit} [{display}] ').strip()
        except EOFError:
            if legacy:
                return None
            raise
        if not answer:
            return None
        if answer.lower() == 'default' and not legacy:
            return setting.default, None
        try:
            return setting.parse(answer), INTERACTIVE_SCENARIO
        except ValueError as exc:
            print(f'{exc}. Try again or press Enter to keep the current value.')


def validate_scenario(values, supplied):
    strict = values['physics_mode'] == 'strict'
    collective = values['rotor_model'] == 'collective'
    if not math.isfinite(values['ground_elevation'] + values['start_position'][2]):
        raise ValueError('Ground elevation plus initial height must give a finite aircraft altitude MSL')
    flight_timing(values['dt'], tuple(values[key] for key in SCENARIO_TIMING_KEYS))
    if values['pitch_mode'] == 'nasa-trim':
        if not strict:
            raise ValueError('NASA trim pitch requires strict physics mode')
        if values['start_attitude'][1] != 0:
            raise ValueError('NASA trim pitch requires the default initial pitch in --start-attitude')
    if strict and any(key in supplied for key in ('rotor_model', 'rotor_ct', 'collective_pitch', 'collective_config')):
        raise ValueError('A prototype rotor model, rotor CT and collective inputs require illustrative physics mode')
    if values['aero_polar'] is not None:
        if not strict:
            raise ValueError('An external aerodynamic polar requires strict physics mode')
        if 'transition_flaps' in supplied:
            raise ValueError('An external aerodynamic polar replaces the flap-indexed aerodynamic tables. Leave flap / flaperon at its default.')
        try:
            TransitionPolar.load(values['aero_polar'])
        except (OSError, ValueError) as exc:
            raise ValueError(f'External aerodynamic polar is unavailable. {exc}') from exc
    if collective:
        if 'rotor_ct' in supplied:
            raise ValueError('The collective model calculates its baseline CT. Leave fixed rotor CT at its default.')
        if values['collective_pitch'] is None:
            raise ValueError('The collective rotor model requires blade collective pitch')
        coefficient = LinearCollectiveModel.load(values['collective_config']).evaluate(
            values['collective_pitch'], allow_illustrative=True)
        if coefficient['value'] is None:
            raise ValueError(f"Collective model unavailable for this scenario. {coefficient['reason']}")
    elif values['collective_pitch'] is not None or values['collective_config'] is not None:
        raise ValueError('Blade collective pitch and collective configuration require the collective rotor model')


def scenario_component(setting, index):
    label, parse, reason = SCENARIO_COMPONENTS[setting.key][index]
    return replace(setting, key=f'{setting.key}.{index}', label=label, default=setting.default[index],
                   parse=parse, reason=reason)


def scenario_input_record(setting, value, source, status=None):
    validation = status if status in ('UNAVAILABLE', 'UNSELECTED') else 'VALID'
    return dict(parameter=setting.label, group=setting.group, units=setting.units, value=value,
                default_value=setting.default, source=source or setting.source,
                status=status or ('USER-SUPPLIED' if source else setting.status),
                applicable_phase=setting.phase, validation_status=validation, reason=setting.reason)


def describe_scenario(settings, values, supplied, *, mode='custom', legacy=False):
    rows = []
    strict = values['physics_mode'] == 'strict'
    collective = values['rotor_model'] == 'collective'
    trim_pitch = strict and values['pitch_mode'] == 'nasa-trim'
    for setting in settings:
        source = supplied.get(setting.key)
        value = values[setting.key]
        if setting.key in SCENARIO_COMPONENTS and not legacy:
            for index, component_value in enumerate(value):
                component = scenario_component(setting, index)
                if trim_pitch and setting.key == 'start_attitude' and index == 1:
                    component = replace(component, phase='Phase 1 / Conversion',
                                        reason='Held initially and during conversion. The steady-trim lookup applies in Phase 2.')
                rows.append(scenario_input_record(component, component_value, supplied.get(component.key, source)))
            continue
        status = 'USER-SUPPLIED / ASSUMED' if source and setting.key == 'rotor_ct' else None
        if strict and setting.key == 'rotor_model':
            value, source, status = 'unsupported', 'TMPE strict physics safeguards', 'UNAVAILABLE'
        elif (strict or collective) and setting.key == 'rotor_ct':
            value, status = None, 'UNAVAILABLE' if strict else 'CALCULATED SEPARATELY'
        elif setting.key == 'transition_flaps' and values['aero_polar'] is not None and source is None:
            value, status = None, 'UNSELECTED'
            setting = replace(setting, reason='The external polar supplies the coefficients for this audit.')
        elif setting.key == 'collective_config' and collective and value is None:
            value, status = DATA_DIR / 'collective_model.json', 'DEFAULT'
        elif setting.key in ('aero_polar', 'collective_config', 'collective_pitch') and value is None:
            status = 'UNSELECTED'
        elif setting.key == 'pitch_mode' and not strict:
            status = 'ILLUSTRATIVE / INITIAL ATTITUDE'
        rows.append(scenario_input_record(setting, value, source, status))
    rows.extend((
        dict(parameter='Simulation mode', group='Scenario', value=mode, units='', default_value='custom',
             source='TMPE entry point', status='SELECTED', applicable_phase='All phases', validation_status='VALID'),
        dict(parameter='Initial altitude MSL', group='Initial state', units='m',
             value=values['ground_elevation'] + values['start_position'][2], default_value=0.0,
             status='CALCULATED', source='Ground elevation MSL plus initial height AGL',
             applicable_phase='Phase 1', validation_status='CALCULATED'),
    ))
    if strict:
        rows.append(dict(parameter='Strict trajectory support', group='Aircraft and controls', units='', value=None,
                         status='UNAVAILABLE', source='TMPE strict physics safeguards', applicable_phase='All phases',
                         validation_status='UNAVAILABLE',
                         reason='Unsupported dynamics remain blocked. Nacelle conversion is a prescribed schedule.'))
    else:
        rows.extend((
            dict(parameter='Pitch and body-rate response', group='Aircraft and controls',
                 value='Integrated from moments', units='', status='ASSUMED', source=FLIGHT_ATTITUDE_SOURCE,
                 applicable_phase='All phases', validation_status='ILLUSTRATIVE',
                 reason='The test controller targets level roll, the initial heading, and climb-rate-dependent pitch'),
            dict(parameter='Rotor H/Y operating inputs', group='Aircraft and controls',
                 value='Equation inputs with software defaults', units='', status='ASSUMED',
                 source='NASA CR-166536 Appendix A and TMPE software defaults',
                 applicable_phase='All phases', validation_status='ILLUSTRATIVE',
                 reason='Unavailable blade harmonics, cyclic, flapping and H inflow coefficient C1R/L use test values'),
            dict(parameter='CG and hub geometry', group='Aircraft and controls',
                 value='Fixed centerline CG', units='', status='ASSUMED', source=FLIGHT_HUB_SOURCE,
                 applicable_phase='All phases', validation_status='ILLUSTRATIVE',
                 reason='The 13,000 lb reference geometry and inertia remain in use at edited masses'),
        ))
    return tuple(rows)


def edit_run_setting(setting, values, supplied, *, component_index=None, legacy=False):
    key = setting.key
    component = scenario_component(setting, component_index) if component_index is not None else setting
    current = values[key] if component_index is None else values[key][component_index]
    entered = read_run_input(component, current, legacy=legacy)
    if entered is None:
        return
    value, source = entered
    if source is not None or (component_index is not None and key in supplied):
        supplied[component.key] = source
    else:
        supplied.pop(component.key, None)
    if component_index is None:
        values[key] = value
    else:
        components = list(values[key])
        components[component_index] = value
        values[key] = tuple(components)


def prompt_custom_scenario(settings, values, supplied):
    print('\nPress Enter to keep the displayed value. Type default to restore an individual setting.')
    print('These are software-test conditions. Ground velocity uses geographic axes. Air-relative velocity subtracts wind.')
    print('\nENVIRONMENTAL CONDITIONS')
    for key in ('wind_speed', 'wind_from', 'air_density', 'temperature', 'ground_elevation'):
        edit_run_setting(settings[key], values, supplied)
    print('\nINITIAL AIRCRAFT CONDITIONS')
    edit_run_setting(settings['start_position'], values, supplied, component_index=2)
    for index in range(3):
        edit_run_setting(settings['start_attitude'], values, supplied, component_index=index)
    print('\nSIMULATION TIMING')
    for key in (*SCENARIO_TIMING_KEYS, 'dt'):
        edit_run_setting(settings[key], values, supplied)

    if not ask_run_choice('Customize advanced settings? [y/N]', default=False, eof_default=False):
        return
    print('\nADVANCED SETTINGS')
    for key in SCENARIO_ADVANCED_KEYS:
        strict = values['physics_mode'] == 'strict'
        collective = values['rotor_model'] == 'collective'
        if key not in supplied:
            if key in ('pitch_mode', 'aero_polar') and not strict:
                continue
            if key in ('rotor_model', 'rotor_ct', 'collective_pitch', 'collective_config') and strict:
                continue
            if (key == 'rotor_ct' and collective) or (key in ('collective_pitch', 'collective_config') and not collective):
                continue
        if key in ('start_position', 'start_velocity'):
            for index in range(2 if key == 'start_position' else 3):
                edit_run_setting(settings[key], values, supplied, component_index=index)
        else:
            edit_run_setting(settings[key], values, supplied)


def reviewed_scenario(settings, args, print_scenario, *, mode='custom', legacy=False):
    values = {setting.key: setting.default for setting in settings}
    supplied = {}
    for setting in settings:
        value = getattr(args, setting.key, None)
        if value is not None:
            values[setting.key], supplied[setting.key] = value, setting.option
    if mode == 'test' and supplied:
        raise ValueError('Use custom mode to override the preprogrammed mathematical test inputs')
    settings_by_key = {setting.key: setting for setting in settings}
    show = args.animate if args.animate is not None else True

    def preview(*, with_playback=True):
        inputs = describe_scenario(settings, values, supplied, mode=mode, legacy=legacy)
        if with_playback:
            decision_source = ('--animate' if show else '--no-animate') if args.animate is not None else (
                'Non-interactive default' if args.non_interactive else 'Animation prompt [Y/n]')
            inputs += (dict(parameter='Show animation', group='Playback', units='', value='Yes' if show else 'No',
                            default_value='Yes', source=decision_source, status='SELECTED',
                            applicable_phase='All phases', validation_status='VALID',
                            reason='CSV reports are saved independently of playback'),)
        phases = dict(zip((phase for phase, _ in FLIGHT_PHASES), (values[key] for key in SCENARIO_TIMING_KEYS)))
        print_scenario(inputs, phases)
        return inputs

    if args.non_interactive or legacy or mode == 'test':
        if legacy and not args.non_interactive and mode == 'custom':
            preview(with_playback=False)
            if args.animate is None:
                show = ask_run_choice('Show the animation after the simulation? [Y/n]', default=True)
            if ask_run_choice('Edit run inputs? [y/N]', default=False):
                print('Press Enter to keep the displayed value. For flap / flaperon use 0:0, 20:12.5, 40:25, or 75:47.')
                for setting in settings:
                    if setting.key not in SCENARIO_NEW_KEYS:
                        edit_run_setting(setting, values, supplied, legacy=True)
        elif not args.non_interactive and args.animate is None:
            show = ask_run_choice('Show the animation after the simulation? [Y/n]', default=True)
        validate_scenario(values, supplied)
        inputs = preview()
    else:
        try:
            prompt_custom_scenario(settings_by_key, values, supplied)
            if args.animate is None:
                show = ask_run_choice('Show the animation after the simulation? [Y/n]', default=True,
                                      eof_default=False)
            while True:
                inputs = preview()
                print('\n[1] Confirm scenario  [2] Edit scenario  [3] Restore defaults  [4] Cancel')
                decision = input('Scenario action [1] ').strip() or '1'
                if decision == '1':
                    try:
                        validate_scenario(values, supplied)
                    except ValueError as exc:
                        print(f'Scenario needs an edit. {exc}')
                    else:
                        break
                elif decision == '2':
                    prompt_custom_scenario(settings_by_key, values, supplied)
                elif decision == '3':
                    values = {setting.key: setting.default for setting in settings}
                    supplied.clear()
                    show = args.animate if args.animate is not None else True
                    print('Scenario defaults restored.')
                elif decision == '4':
                    return None
                else:
                    print('Choose 1, 2, 3 or 4.')
        except (EOFError, KeyboardInterrupt):
            return None

    return values, supplied, inputs, show, tuple(values[key] for key in SCENARIO_TIMING_KEYS)


STRICT_SCENARIO_LIMIT = ('Strict load audit. Phase 1 and Phase 2 cannot advance without complete loads. '
                         'Conversion follows a prescribed nacelle schedule with the initial aircraft state held.')


def simulate_strict_scenario(aircraft, environment, polar, initial, config, timestep_s, *, pitch_mode):
    """Audit a supplied state using the existing strict transition model."""
    phases, total_duration = flight_timing(timestep_s, config.phase_durations_s)
    if any(rotor_input_number(value, positive=True) is None for value in (config.mass_kg, config.rotor_rpm)):
        raise ValueError('Flight mass and rotor RPM must be positive')
    start_angle = validate_transition_angle(config.nacelle_start_deg)
    end_angle = validate_transition_angle(config.nacelle_end_deg)
    aircraft = copy(aircraft)
    aircraft.diagnostics = {name: dict(record) for name, record in aircraft.diagnostics.items()}
    aircraft.design_gross = config.mass_kg / LB_TO_KG
    aircraft.hover_rotor_rpm = config.rotor_rpm
    aircraft.scenario_rotor_rpm_source = None if config.rpm_source == FLIGHT_RPM_SOURCE else config.rpm_source
    aircraft.nacelle_angle_deg = start_angle
    phase1, conversion, phase2 = (duration for _, duration in phases)
    takeoff = simulate_takeoff(aircraft, environment, phase1, timestep_s)
    blocker = takeoff['motion']['reason']
    if takeoff['motion']['status'] == 'UNAVAILABLE':
        blocker = '. '.join(takeoff[side]['reason'] for side in ('left', 'right'))
    roll, pitch, heading = map(math.degrees, (initial.roll, initial.pitch, initial.yaw))
    heading %= 360
    north, east, down = initial.ground_velocity_ned
    cosine, sine = math.cos(initial.yaw), math.sin(initial.yaw)
    forward, right = cosine * north + sine * east, -sine * north + cosine * east
    handoff = replace(initialize_transition(takeoff), heading_deg=heading, roll_attitude_deg=roll,
                      pitch_attitude_deg=pitch, height_agl_m=initial.height_agl_m, vertical_velocity_mps=-down,
                      forward_velocity_mps=forward, lateral_velocity_mps=right,
                      forward_distance_m=cosine * initial.north_m + sine * initial.east_m,
                      lateral_distance_m=-sine * initial.north_m + cosine * initial.east_m,
                      body_rates_rad_s=initial.body_rates_rad_s)
    takeoff['animation_frames'] = (dict(
        animation_state_fields(handoff), phase='Phase 1', left=takeoff['left'], right=takeoff['right'],
        balance=takeoff['balance'], rotor_model=takeoff['rotor_model'], trajectory_status='NOT ADVANCED',
        first_physics_blocker=blocker, aero_status='UNAVAILABLE', aero_reason=blocker,
    ),)

    result = simulate_transition(
        takeoff, aircraft, environment, polar, phase2, timestep_s,
        (end_angle, end_angle), handoff_state=handoff, conversion_duration_s=conversion,
        heading_deg=heading, roll_attitude_deg=roll, initial_body_rates_rad_s=initial.body_rates_rad_s,
        prescribed_start_height_m=initial.height_agl_m, initial_velocity_mps=(forward, right, -down),
        pitch_mode=pitch_mode, pitch_attitude_deg=pitch if pitch_mode == 'user' else None,
        force_demonstration=False, hy_mode='equation', capture_animation=True,
    )
    trace = build_animation_trace(environment, takeoff, result, phase1_duration=phase1, phase2_duration=phase2)
    requested_starts = {'Phase 1': 0.0, 'Conversion': phase1, 'Phase 2': phase1 + conversion}
    wind = trace['wind_velocity_ned_mps']
    air = tuple(component - wind_component for component, wind_component in zip(initial.ground_velocity_ned, wind))
    for row in trace['frames']:
        phase = row['phase']
        phase_time = row.get('phase2_time_s') if phase == 'Phase 2' else row.get('conversion_time_s')
        row.update(
            transition_environment_audit(environment),
            physics_mode='strict', phase_time_s=0.0 if phase_time is None else phase_time,
            requested_phase_start_time_s=requested_starts[phase],
            nacelle_schedule_status='PRESCRIBED LINEAR COMMAND' if phase == 'Conversion' else 'HELD',
            north_distance_m=initial.north_m, east_distance_m=initial.east_m,
            north_velocity_mps=north, east_velocity_mps=east, down_velocity_mps=down,
            ground_elevation_msl_m=environment.ground_elevation_msl_m,
            altitude_msl_m=environment.altitude_msl_m(initial.height_agl_m),
            wind_north_mps=wind[0], wind_east_mps=wind[1], wind_down_mps=wind[2],
            air_north_mps=air[0], air_east_mps=air[1], air_down_mps=air[2],
            spatial_airspeed_mps=math.hypot(*air), mass_kg=config.mass_kg,
            weight_source='Scenario mass × standard gravity',
        )
        if phase == 'Phase 1':
            flow = calculate_aoa(initial, environment, aircraft.wing_incidence_deg)
            row.update(airspeed_mps=flow['speed'], mach=flow['speed'] / speed_of_sound_mps(environment.temperature),
                       body_u_mps=flow['body'][0], body_v_mps=flow['body'][1], body_w_mps=flow['body'][2],
                       geometric_wing_aoa_deg=None if flow['alpha'] is None else math.degrees(flow['alpha']),
                       geometric_wing_aoa_status=flow['status'],
                       level_to_body=transition_body_rotation(handoff), aircraft_weight_n=config.mass_kg * G)
    phase_elapsed = trace['phase_elapsed']
    trace.update(transition_status='BLOCKED', transition_reason=f'Phase 1: {blocker} | Phase 2: {result["reason"]}',
                 total_duration_s=total_duration, simulated_duration_s=sum(phase_elapsed.values()),
                 aircraft_motion_duration_s=phase_elapsed['Phase 1'] + phase_elapsed['Phase 2'],
                 ground_elevation_msl_m=environment.ground_elevation_msl_m,
                 physics_mode='strict', assumptions=(STRICT_SCENARIO_LIMIT,), animation_note=STRICT_SCENARIO_LIMIT)
    return trace


def predict_validation_condition(values):
    return VALIDATION_PHYSICS['predict_condition'](
        values, calculate_hover=calculate_xv15_isolated_hover, calculate_shaft_power=calculate_xv15_shaft_power,
        hover_rotor_diameter_m=XV15_GTRS_ROTOR_GEOMETRY[0] * .3048, watts_per_hp=SHP_TO_W,
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description='TMPE XV-15 prototype · custom flight simulation and experimental validation')
    aircraft = Aircraft()
    settings = scenario_inputs(aircraft)
    for setting in settings:
        parser.add_argument(setting.option, type=setting.parse_cli,
                            help=f'{setting.label} ({setting.units})' + (f'. {setting.reason}' if setting.reason else ''))
    parser.add_argument('--non-interactive', action='store_true',
                        help='accept the displayed scenario and default animation choice without prompts')
    animation = parser.add_mutually_exclusive_group()
    animation.add_argument('--animate', '--show-animation', dest='animate', action='store_true', default=None,
                           help='explicitly show the animation after a completed run')
    animation.add_argument('--no-animate', '--no-animation', dest='animate', action='store_false',
                           help='skip opening the animation')
    parser.add_argument('--output-dir', type=Path, default=Path('output'),
                        help='parent directory for unique run folders (default output)')
    parser.add_argument('--transition-audit', type=Path, help='optional additional path for the complete step audit')
    parser.add_argument('--animation-export', type=Path, help='optional HTML or GIF animation export path')
    parser.add_argument('--plots', choices=('coefficients', 'history', 'all'), help='save PNG plots in the run folder')
    parser.add_argument('--cp-tolerance-pct', type=float, metavar='PERCENT', help=argparse.SUPPRESS)
    validation_inputs = parser.add_mutually_exclusive_group()
    validation_inputs.add_argument('--validation-inputs', type=Path, metavar='CSV',
                                   help='operating conditions for custom experimental validation')
    validation_inputs.add_argument('--validation-run', action='append', type=Path, metavar='FOLDER',
                                   help='compare a saved validation prediction (repeat for additional folders)')
    parser.add_argument('--validation-reference', type=Path, metavar='CSV',
                        help='held-out measurements to load after saving the validation predictions')
    standalone = parser.add_mutually_exclusive_group()
    standalone.add_argument('--mode', choices=('custom', 'test', 'benchmark', 'experimental'),
                            metavar='{custom,experimental}', help='choose custom flight simulation or experimental validation')
    standalone.add_argument('--check-nasa-wing-lookup', action='store_true', help=argparse.SUPPRESS)
    standalone.add_argument('--trim-benchmark', action='store_true', help=argparse.SUPPRESS)
    standalone.add_argument('--experimental-validation', action='store_const', const='experimental', dest='mode',
                            help='run custom experimental validation')
    standalone.add_argument('--xv15-hover-regression', action='store_const', const='hover_regression', dest='mode',
                            help=argparse.SUPPRESS)
    args = parser.parse_args(argv)
    validation_options = args.validation_inputs or args.validation_run or args.validation_reference
    if args.check_nasa_wing_lookup:
        if args.cp_tolerance_pct is not None or validation_options:
            parser.error('--check-nasa-wing-lookup cannot be combined with validation options')
        return check_nasa_wing_lookup()
    mode = 'benchmark' if args.trim_benchmark else args.mode or ('experimental' if validation_options else None)
    legacy = mode is None and not sys.stdin.isatty() and not args.non_interactive
    if mode is None:
        mode = 'custom' if legacy or args.non_interactive else select_simulation_mode()
    if mode is None:
        print('Simulation cancelled.')
        return 0
    if args.cp_tolerance_pct is not None and mode != 'hover_regression':
        parser.error('--cp-tolerance-pct requires --xv15-hover-regression')
    if validation_options and mode != 'experimental':
        parser.error('--validation-inputs, --validation-run and --validation-reference require experimental mode')
    if mode in ('test', 'benchmark', 'experimental', 'hover_regression'):
        overrides = [setting.option for setting in settings if getattr(args, setting.key) is not None]
        if overrides:
            parser.error(f'{mode} mode does not use flight simulation options {", ".join(overrides)}')
    if mode == 'experimental':
        if args.animate or args.animation_export or args.transition_audit or args.plots:
            parser.error('experimental mode generates its own reports and state plots')
        interactive = sys.stdin.isatty() and not args.non_interactive
        if args.validation_run and not args.validation_reference:
            parser.error('--validation-run requires --validation-reference')
        if not interactive and not (args.validation_inputs or args.validation_run):
            parser.error('experimental mode requires --validation-inputs or --validation-run for non-interactive use')
        validation = runpy.run_path(str(PROJECT_DIR / 'tmpe_experimental_validation.py'))
        try:
            return validation['run_custom_validation'](args, VALIDATION_PHYSICS, predict_validation_condition,
                                                       interactive=interactive)
        except (EOFError, KeyboardInterrupt):
            print('\nExperimental validation cancelled.')
            return 0
        except (OSError, ValueError) as exc:
            print(f'Experimental validation could not complete — {exc}', file=sys.stderr)
            return 1
    if mode == 'hover_regression':
        validation = runpy.run_path(str(PROJECT_DIR / 'tmpe_experimental_validation.py'))
        tolerance = args.cp_tolerance_pct
        if tolerance is None:
            tolerance = validation['DEFAULT_CP_TOLERANCE_PCT']
        if not math.isfinite(tolerance) or tolerance < 0:
            parser.error('--cp-tolerance-pct must be finite and nonnegative')
        try:
            return validation['run_xv15_experimental'](DATA_DIR, args.output_dir, calculate_xv15_isolated_hover,
                                                       tolerance_pct=tolerance)
        except (OSError, ValueError) as exc:
            print(f'Experimental validation could not complete: {exc}', file=sys.stderr)
            return 1
    if mode == 'benchmark':
        return XV15_TRIM_BENCHMARK['report_xv15_trim_benchmark'](
            aircraft, XV15RotorInputs, XV15RotorOperatingPoint, XV15InPlaneState, calculate_xv15_rotor_flow,
            XV15_LATERAL_MAST_TILT_DEG, XV15_MAST_TILT_SOURCE,
            blade_inputs=xv15_gtrs_blade_inputs(aircraft), use_report_geometry=True,
            calculate_shaft_power=calculate_xv15_shaft_power)

    report = runpy.run_path(str(PROJECT_DIR / 'tmpe_run_report.py'))
    try:
        reviewed = reviewed_scenario(settings, args, report['print_scenario'], mode=mode, legacy=legacy)
    except (ValueError, OSError, OverflowError) as exc:
        parser.error(str(exc))
    if reviewed is None:
        print('Simulation cancelled.')
        return 0
    values, supplied, inputs, show, durations = reviewed
    north, east, height = values['start_position']
    vn, ve, up = values['start_velocity']
    roll_deg, pitch_deg, heading_deg = values['start_attitude']
    roll, pitch, heading = map(math.radians, (roll_deg, pitch_deg, heading_deg % 360))
    initial = FlightState(north_m=north, east_m=east, height_agl_m=height, ground_velocity_ned=(vn, ve, -up),
                          roll=roll, pitch=pitch, yaw=heading,
                          body_rates_rad_s=tuple(map(math.radians, values['start_rates'])))
    try:
        environment = Environment(windspeed=values['wind_speed'], winddirection=values['wind_from'],
                                  air_density=values['air_density'], temperature=values['temperature'],
                                  ground_elevation_msl_m=values['ground_elevation'],
                                  input_statuses={environment_key: 'USER-SUPPLIED' if setting_key in supplied else 'DEFAULT'
                                                  for environment_key, setting_key in (
                                                      ('air_density', 'air_density'), ('temperature', 'temperature'),
                                                      ('windspeed', 'wind_speed'), ('winddirection', 'wind_from'),
                                                      ('ground_elevation_msl_m', 'ground_elevation'))})
        strict = values['physics_mode'] == 'strict'
        ct, ct_source = values['rotor_ct'], supplied.get('rotor_ct', FLIGHT_CT_SOURCE)
        ct_status, ct_reason = 'ASSUMED', ''
        if not strict and values['rotor_model'] == 'collective':
            model = LinearCollectiveModel.load(values['collective_config'])
            coefficient = model.evaluate(values['collective_pitch'], allow_illustrative=True)
            ct_status = 'CALCULATED / ' + coefficient['calibration_status']
            ct, ct_source, ct_reason = coefficient['value'], coefficient['source'], coefficient['reason']
            inputs += (dict(parameter='Effective baseline CT', group='Aircraft and controls', value=ct, units='1',
                            source=f'{ct_source} ({coefficient["configuration_source"]})', status=ct_status,
                            reason=ct_reason, applicable_phase='All phases', validation_status='VALID',
                            default_value=values['rotor_ct']),
                       dict(parameter='Collective model configuration contents', group='Aircraft and controls',
                            value=json.dumps(model.parameters, sort_keys=True), units='', status='USER-SUPPLIED',
                            source=coefficient['configuration_source'], applicable_phase='All phases', validation_status='VALID'))
        config = FlightConfiguration(values['mass_kg'], values['rotor_rpm'], ct,
                                     values['nacelle_start'], values['nacelle_end'], durations,
                                     supplied.get('rotor_rpm', FLIGHT_RPM_SOURCE), ct_source,
                                     ct_status=ct_status, ct_reason=ct_reason)
        if values['aero_polar'] is not None:
            polar = TransitionPolar.load(values['aero_polar'])
            inputs += (dict(parameter='External wing polar data', group='Aircraft and controls', value=json.dumps(polar.rows),
                            units='° / 1 / 1', source=polar.source, status=polar.status,
                            reason='Rows contain geometric wing AoA, CL and CD', applicable_phase='Phase 2',
                            validation_status='VALID'),)
        else:
            polar = XV15WingPylonPolar.load(values['transition_flaps'])
        print('\nRunning the reviewed scenario...', flush=True)
        if strict:
            trace = simulate_strict_scenario(aircraft, environment, polar, initial, config, values['dt'],
                                             pitch_mode=values['pitch_mode'])
        else:
            trace = simulate_flight(aircraft, environment, polar, values['dt'], initial=initial, config=config)
        trace.update(scenario_mode=mode, physics_mode=values['physics_mode'])
        for row in trace['frames']:
            row.update(scenario_mode=mode, physics_mode=values['physics_mode'])
            row.setdefault('rotor_model', values['rotor_model'])
            row.setdefault('weight_source', 'Calculated from scenario mass and standard gravity')
    except (ValueError, OSError, OverflowError) as exc:
        parser.error(str(exc))
    report['report_flight'](trace, inputs)
    write_run_records = runpy.run_path(str(PROJECT_DIR / 'tmpe_run_records.py'))['write_run_records']
    try:
        run_dir = write_run_records(trace, inputs, args.output_dir, audit_copy=args.transition_audit)
        stage2_result = dict(rows=[dict(row, run_id=run_dir.name, sample_index=index)
                                   for index, row in enumerate(trace['frames']) if row['phase'] == 'Phase 2'],
                             status=trace['transition_status'], reason=trace['transition_reason'])
        checkpoints = report['closest_checkpoints'](stage2_result['rows'], 'Phase 2') if stage2_result['rows'] else ()
        report_transition_csvs(stage2_result, checkpoints, None, report_dir=run_dir)
    except OSError as exc:
        print(f'Run reports could not be saved — {exc}', file=sys.stderr)
        return 1
    print(f'Run reports saved — {run_dir.resolve()}')
    if args.plots:
        try:
            write_plots = runpy.run_path(str(PROJECT_DIR / 'tmpe_plots.py'))['write_plots']
            for path in write_plots(args.plots, run_dir, read_tables=XV15WingPylonPolar.read_tables, trace=trace):
                print(f'Plot saved — {path}')
        except (ImportError, OSError, RuntimeError, ValueError) as exc:
            print(f'Plots unavailable — {exc}')
    exit_code = int(trace['transition_status'] != 'COMPLETED')
    if exit_code and args.non_interactive and args.animate is None:
        if args.animation_export is None:
            return exit_code
        show = False
    if not show and args.animation_export is None:
        print('Animation declined.')
        return exit_code

    print('Starting animation.' if show else 'Saving the requested animation export.', flush=True)
    sys.path.insert(0, str(PROJECT_DIR))
    try:
        show_animation = runpy.run_path(str(PROJECT_DIR / 'tmpe_animation.py'))['show_animation']
        show_animation(trace, export_path=args.animation_export, display=show,
                       default_export_path=run_dir / 'tmpe-flight.html')
    except (ImportError, OSError, RuntimeError, ValueError) as exc:
        print(f'Animation unavailable — {exc}')
    finally:
        sys.path.pop(0)
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())


# B. DETAILED VARIABLE WORD BANK
# ============================================================
# Read entries as: variable name = meaning (units, where applicable).
# Some short names are reused locally; their meanings depend on the function.
# Dictionary keys such as flow['air_world'] use the same definitions below.
#
# +--------------------------------------------------------------------+
# | B1. COORDINATES, UNITS AND PHYSICS TERMS
# +--------------------------------------------------------------------+
# NED / world       = Earth-fixed axes: north, east, down, in that order.
# body              = Aircraft-fixed axes: forward, right, down.
# wing              = Wing-fixed axes: forward along chord, right, down.
# chord             = Line from the wing's leading edge to its trailing edge.
# chord plane       = The forward/down (x/z) plane; excludes sideways flow.
# AoA / alpha       = Angle of attack, calculated with atan2(down, forward).
# incidence         = Fixed wing mounting angle relative to the aircraft body;
#                     positive incidence raises the wing's leading edge.
# freestream        = Airflow before local rotor wash or induced-flow effects.
# rad / deg / °     = Radians / degrees; calculations use radians unless named
#                     *_deg, *_degrees, winddirection, or wind_direction.
# ft / ft2 / m2     = Feet / square feet / square metres.
# CL / CD / Cm      = Lift / drag / pitching-moment coefficients. The XML does
#                     not provide a supported model for these coefficients.
# None              = Unknown or unavailable value; it does not mean zero.
#
# +--------------------------------------------------------------------+
# | B2. FILE LOCATIONS AND CONSTANTS
# +--------------------------------------------------------------------+
# PROJECT_DIR       = Folder containing this Python file.
# DATA_DIR          = Folder containing the aircraft XML data.
# G                 = Standard gravitational acceleration (m/s²), used for weight.
# FLOW_EPS_MPS      = Minimum chord-plane speed for a defined AoA (m/s).
#                     This threshold does not turn small forces into zero.
#
# +--------------------------------------------------------------------+
# | B3. XML LOADING
# +--------------------------------------------------------------------+
# filename          = Name of the XML file to read inside DATA_DIR.
# file_path         = Full path to that XML file.
# root              = Top-level XML element in the loaded document.
# element           = XML element currently being inspected.
# name              = Requested XML element's 'name' attribute.
# tag_path          = Path through XML tags to the requested element.
# attribute         = Optional XML attribute to read instead of element text.
# value             = Value being loaded, formatted, or entered by the user.
# loader            = Function used to load one aircraft parameter.
# args              = Arguments passed to loader in try_load(); in main(),
#                     the parsed command-line options instead.
# error             = Caught XML, file-reading, or numeric conversion error.
#
# +--------------------------------------------------------------------+
# | B4. AIRCRAFT DATA (attributes of aircraft / self)
# +--------------------------------------------------------------------+
# aircraft          = Aircraft object holding geometry and mass data from XML.
# self              = The current Aircraft or Environment object in a method.
# design_gross      = Aircraft design gross weight as supplied by XML (lb).
# wing_span_ft      = Wingtip-to-wingtip distance (ft).
# wing_area_ft2     = Wing reference area (ft²).
# wing_area_m2      = The same wing reference area converted to m².
# wing_chord_ft     = Wing chord length from XML (ft).
# wing_aspect_ratio = Wing span squared divided by wing area (dimensionless).
# wing_incidence_deg = Wing mounting angle loaded from XML (degrees).
# fuselage_length_ft / fuselage_width_ft / fuselage_height_ft
#                   = Aircraft fuselage dimensions (ft); scalar width remains unknown.
# rotor_diameter_ft = Diameter of one rotor disk (ft).
# rotor_blades_per_hub = Number of blades attached to each rotor hub.
# rotor_hub_positions = Supplied tilt-axis locations in FS/BL/WL datum feet;
#                       aft/right/up, not CG-centered body coordinates.
#
# +--------------------------------------------------------------------+
# | B5. ENVIRONMENT AND PRESCRIBED AIRCRAFT STATE
# +--------------------------------------------------------------------+
# environment       = Environment object holding the conditions below.
# windspeed         = Horizontal wind speed (m/s), never negative.
# winddirection     = Direction wind comes FROM, clockwise from north (degrees).
# wind_direction    = User-entered value used to set winddirection.
# air_density / density = Air density (kg/m³); density is the user input.
# temperature       = Air temperature (°C).
# altitude          = Ground elevation above sea level (m), not height AGL.
# state             = AircraftState object: prescribed velocity and attitude.
# ground_velocity_ned = Aircraft velocity over the ground: north/east/down (m/s).
# roll / pitch / yaw = Aircraft orientation angles (radians): positive means
#                      right wing down / nose up / turning north toward east.
# angles            = Roll/pitch/yaw tuple in degrees for report_aoa().
#
# +--------------------------------------------------------------------+
# | B6. ROTATIONS AND AIRFLOW CALCULATIONS
# +--------------------------------------------------------------------+
# cr / sr           = Cosine / sine of roll (dimensionless).
# cp / sp           = Cosine / sine of pitch (dimensionless).
# cy / sy           = Cosine / sine of yaw (dimensionless).
# matrix / rotation = Rotation matrix; rotation changes NED to body coordinates.
# row               = One row of a matrix.
# vector            = Three-component quantity being rotated or displayed.
# a / b             = Matching matrix-row/vector components in transform().
# speed             = Wind speed in wind_velocity_ned(); aircraft airspeed
#                     magnitude in a flow dictionary (both m/s).
# from_degrees      = Wind FROM direction passed to wind_velocity_ned() (degrees).
# direction         = The same wind direction converted to radians.
# values            = State/wind numbers collected for finite-value validation.
# v                 = A local number during validation/formatting; also the
#                     wing's sideways velocity when unpacking (u, v, w).
# wind              = Wind velocity toward its destination, in NED axes (m/s).
# g / w             = Ground/wind components in the air_world subtraction.
#                     Elsewhere w means the wing's down-axis airspeed component.
# air_world         = Aircraft velocity relative to air, in NED axes (m/s):
#                     ground_velocity_ned minus wind. Example: northward ground
#                     speed 10 minus northward wind 3 gives airspeed north 7.
# body              = That same air-relative velocity in body axes (m/s).
# body_alpha        = AoA relative to the BODY forward axis (radians); this
#                     does not yet account for wing mounting incidence.
# incidence_deg     = Wing mounting angle passed into calculate_aoa() (degrees).
# i                 = That wing incidence converted to radians.
# wing_rotation     = Matrix changing body coordinates to wing coordinates.
# wing              = Air-relative velocity in wing axes (m/s), or None when
#                     wing incidence is missing.
# u / v / w         = Wing forward / right / down velocity components (m/s).
# alpha             = WING AoA including incidence (radians), or None when
#                     incidence is missing or chord-plane airflow is too small.
# chord_speed       = Magnitude of wing forward/down velocity (m/s).
# _                 = An unpacked component that this calculation does not use.
# result / flow     = Dictionary of airflow vectors, rotations, speed, AoA,
#                     and a status explaining whether wing AoA is available.
#                     These velocities describe aircraft motion relative to air;
#                     incoming airflow points in the opposite direction.
#
# +--------------------------------------------------------------------+
# | B7. AERODYNAMIC RESULTS
# +--------------------------------------------------------------------+
# aero              = Dictionary containing aerodynamic status and force.
# status            = Text explaining availability of AoA or aerodynamic force.
# force_body_n      = Wing freestream force tuple in body axes (N); None when
#                     unavailable. Exactly zero freestream gives a zero tuple.
# regime            = Extra status text for unsupported flow directions.
# airspeed          = Aircraft speed relative to air in calculate_lift() (m/s).
# lift_coefficient  = Supplied CL value (dimensionless); no verified model yet.
# lift              = Display text for wing lift; not a calculated force value.
#
# +--------------------------------------------------------------------+
# | B8. DISPLAY, INPUT AND PROGRAM OPTIONS
# +--------------------------------------------------------------------+
# displayed         = Rounded TEXT made from a number, e.g. '3.14'; used only
#                     for output. The original number keeps its full precision.
# places            = Number of decimal places to show.
# unit              = Unit text appended to a displayed number/vector.
# reason            = Explanation shown when a value is unavailable.
# label             = Heading/name printed beside a value or matrix.
# prompt            = Question shown when requesting user input.
# default           = Value used when the user presses Enter without typing.
# minimum           = Lowest accepted numeric input, when a limit is supplied.
# answer            = User's typed response, with surrounding spaces removed.
# suffix            = Prompt text showing a default or an unknown-value option.
# parser            = Command-line argument parser.
# argv              = Command-line arguments supplied to main(); None uses the
#                     arguments with which the program was launched.
# verbose           = Option enabled by -v or --verbose (args.verbose).
# ============================================================
#
# DIAGNOSTIC WORD BANK
# diagnostics       = Dictionary mapping parameter names to load records.
# records           = Shared diagnostic ledger passed to the XML loader.
# row               = One load record; in matrix calculations, a matrix row.
# name              = Python parameter name used as a diagnostic record key.
# meaning           = Human-readable description of a parameter.
# path              = XML element path, optionally ending in /@attribute.
# unit / source_unit = Output units / original XML units before conversion.
# used              = Whether a parameter is used in the live physics path.
# citation          = Source, location and provenance metadata from XML.
# reason            = Explanation of a load status or calculation blocker.
# dependencies      = Input record names required by a derived field.
# geometry_recovery = Supplied geometry items with their per-item citations.
# LOADED            = Value parsed successfully; not proof of verification.
# UNVERIFIED        = XML explicitly marks the supplied data as unverified.
# MISSING           = Absent data or an intentionally unavailable value.
# INVALID           = Malformed XML, incompatible units or invalid content.
# CALCULATED        = A numerical physics result was produced, including zero.
# UNAVAILABLE       = Required data or supported assumptions are missing.
# UNSUPPORTED       = Operating condition lies outside current model support.
# NOT IMPLEMENTED   = The calculation does not exist yet.
# diagnostics option = --diagnostics prints the ledger and physics blockers.

# VERTICAL TAKEOFF WORD BANK
# left/right_proprotor_thrust_n = Separate rotor-axis thrust magnitudes (N).
# total_rotor_vertical_force_n = Sum of projected upward rotor forces (N).
# aircraft_weight_n = Selected takeoff mass times standard gravity (N).
# net_vertical_force_n = Rotor vertical force + other vertical loads - weight.
# vertical_acceleration_mps2 = Upward acceleration; includes ground support in motion result.
# vertical_velocity_mps = Upward speed (m/s), distinct from NED down velocity.
# height_agl_m = Height above runway (m), never MSL field elevation.
# force_provider = Explicit external force law for integration; not aircraft reference data.
# timestep_s = Seconds per force evaluation and constant-acceleration step.

# FIXED CT PROTOTYPE WORD BANK
# prototype_thrust_coefficient = XML illustrative CT assumption, dimensionless.
# ct_override = Explicit experimental CT assumption for one rotor call or both CLI rotors.
# rotor_model = CLI defaults to prototype-collective; explicit prototype-fixed-ct preserves regression mode.
#               Low-level APIs retain unsupported defaults for explicit model selection.
# angular_speed_rad_s = RPM * 2*pi/60, radians per second.
# disk_area_m2 = pi * radius_m**2; precise circular area, not rounded XML area.
# excluded_loads = Effects intentionally omitted, not measured zero physical loads.

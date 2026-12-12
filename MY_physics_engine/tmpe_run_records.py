"""Write per-run CSV records from the exact states evaluated by TMPE."""

import csv
from datetime import datetime, timezone
import math
from pathlib import Path
from shutil import copyfileobj
import sys
from tempfile import mkdtemp


TIME_FIELDS = ('run_id', 'sample_index', 'phase', 'phase_time_s', 'simulation_time_s',
               'scenario_mode', 'physics_mode')
ENVIRONMENT_FIELDS = (
    'air_density_kg_m3', 'temperature_c', 'wind_speed_mps', 'wind_from_deg',
    'wind_north_mps', 'wind_east_mps', 'wind_down_mps', 'air_north_mps', 'air_east_mps', 'air_down_mps',
    'ground_elevation_msl_m', 'height_agl_m', 'altitude_msl_m',
)
STATE_FIELDS = (
    'state_update_dt_s', 'north_distance_m', 'east_distance_m', *ENVIRONMENT_FIELDS,
    'north_velocity_mps', 'east_velocity_mps', 'vertical_velocity_mps', 'airspeed_mps', 'spatial_airspeed_mps',
    'roll_attitude_deg', 'pitch_attitude_deg', 'heading_deg', 'pitch_target_deg', 'heading_target_deg',
    'body_p_rad_s', 'body_q_rad_s', 'body_r_rad_s', 'left_nacelle_deg', 'right_nacelle_deg',
    'nacelle_schedule_status', 'conversion_status',
)
BALANCE_FIELDS = (
    'mass_kg', 'aircraft_weight_n', 'ground_support_n',
    'total_body_fx_n', 'total_body_fy_n', 'total_body_fz_n',
    'net_forward_n', 'net_right_n', 'net_up_n',
    'forward_acceleration_mps2', 'lateral_acceleration_mps2', 'vertical_acceleration_mps2',
    'total_body_roll_moment_nm', 'total_body_pitch_moment_nm', 'total_body_yaw_moment_nm',
)
ROTOR_FORCE_FIELDS = tuple(
    f'{side}_rotor_{component}{suffix}'
    for side in ('left', 'right')
    for component in ('t', 'h', 'y')
    for suffix in ('_n', '_status', '_source', '_reason')
)
LOOKUP_FIELDS = tuple(
    f'{coefficient}_lookup_{field}'
    for coefficient in ('cl', 'cd')
    for field in ('kind', 'source', 'csv', 'rows', 'mach_band', 'interpolation', 'reason')
)
ROTOR_SETTING_FIELDS = (
    'rotor_model', 'rotor_baseline_ct', 'rotor_baseline_ct_status', 'rotor_baseline_ct_source',
    'rotor_baseline_ct_reason', 'rotor_baseline_thrust_n',
    *(f'{side}_rotor_rpm{suffix}' for side in ('left', 'right') for suffix in ('', '_status', '_source')),
)
HISTORY_FIELDS = (
    *STATE_FIELDS, 'mass_kg', *ROTOR_SETTING_FIELDS,
    'left_rotor_t_n', 'right_rotor_t_n',
    'left_rotor_h_n', 'left_rotor_y_n', 'right_rotor_h_n', 'right_rotor_y_n',
    'flap_deg', 'flaperon_deg', 'wing_alpha_deg', 'cl', 'cd', 'lift_n', 'drag_n', *BALANCE_FIELDS,
    'trajectory_status', 'attitude_response_status', 'attitude_response_source',
    'left_hy_integration_status', 'right_hy_integration_status',
    *ROTOR_FORCE_FIELDS, 'aero_status', 'cl_lookup_kind', 'cd_lookup_kind',
    'cl_lookup_source', 'cd_lookup_source', 'aero_reason',
)
AERO_FIELDS = (
    *ENVIRONMENT_FIELDS,
    'body_u_mps', 'body_v_mps', 'body_w_mps', 'airspeed_mps', 'spatial_airspeed_mps', 'mach', 'q_pa',
    'geometric_wing_aoa_deg', 'geometric_wing_aoa_status',
    'flap_deg', 'flaperon_deg', 'beta_m_deg', 'table_mast_deg', 'wing_alpha_deg',
    'cl', 'cd', 'lift_n', 'drag_n', *LOOKUP_FIELDS,
)
ROTOR_FIELDS = (
    *ENVIRONMENT_FIELDS, 'body_u_mps', 'body_v_mps', 'body_w_mps',
    'body_p_rad_s', 'body_q_rad_s', 'body_r_rad_s',
    'left_nacelle_deg', 'right_nacelle_deg', *ROTOR_SETTING_FIELDS, *ROTOR_FORCE_FIELDS,
)
DIAGNOSTIC_FIELDS = (
    'run_status', 'run_stop_reason', 'requested_run_duration_s', 'completed_run_duration_s',
    'requested_phase_duration_s', 'completed_phase_duration_s',
    'first_physics_blocker', 'first_force_blocker', 'force_balance_status', 'force_balance_reason',
    'run_assumptions', 'trajectory_status', 'attitude_response_status', 'attitude_response_source',
    'excluded_loads', 'body_rate_geometry_blocker', 'hub_geometry_status', 'hub_geometry_source',
    'rotor_flow_status', 'rotor_flow_source', 'rotor_flow_assumptions', 'assumed_hy_input_fields',
    'left_hy_integration_status', 'right_hy_integration_status',
    *(f'{side}_nasa_rotor_{axis}_first_blockers' for side in ('left', 'right') for axis in ('h', 'y')),
    *ROTOR_SETTING_FIELDS, *ROTOR_FORCE_FIELDS, 'wing_alpha_status', 'wing_alpha_source',
    'rotor_flow_correction_status', 'rotor_flow_correction_reason',
    'wing_pylon_lookup_query', 'wing_pylon_lookup_status',
    'aero_status', 'aero_source', 'aero_reason', 'wing_assumptions', *LOOKUP_FIELDS,
)
INPUT_FIELDS = ('run_id', 'group', 'parameter', 'value', 'units', 'default_value',
                'source', 'applicable_phase', 'validation_status', 'status', 'reason')
PHASE_FILES = (
    ('Phase 1', 'phase_1_history.csv'),
    ('Conversion', 'transition_history.csv'),
    ('Phase 2', 'phase_2_history.csv'),
)


def write_csv(path, fields, rows):
    with path.open('x', encoding='utf-8', newline='') as stream:
        writer = csv.DictWriter(stream, dict.fromkeys(fields), extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def diagnostic_row(trace, row):
    assumed_hy_inputs = (
        field.removesuffix('_source') for field, source in row.items()
        if field.startswith(('left_in_plane_', 'right_in_plane_')) and field.endswith('_source')
        and source and 'assum' in source.lower() and row.get(field.removesuffix('_source')) is not None
    )
    phase = row['phase']
    return dict(
        row, run_status=trace['transition_status'], run_stop_reason=trace['transition_reason'],
        requested_run_duration_s=math.fsum(trace['phase_durations'].values()),
        completed_run_duration_s=trace['frames'][-1]['simulation_time_s'],
        requested_phase_duration_s=trace['phase_durations'][phase],
        completed_phase_duration_s=trace['phase_elapsed'][phase],
        run_assumptions=' | '.join(trace['assumptions']),
        assumed_hy_input_fields=', '.join(assumed_hy_inputs),
    )


def write_run_records(trace, inputs, output_root=Path('output'), *, audit_copy=None):
    """Write exact states to a new directory and return its absolute path.

    The trace provides phase-local times and contains both evaluations at shared
    phase boundaries. Each report joins to the audit on run_id and sample_index.
    Net force and acceleration columns give the free-flight balance before runway
    support. The positive upward reaction is in ground_support_n.
    Inputs are records with parameter, value, units, source, and status fields.
    """
    output_root = Path(output_root).expanduser().resolve()
    output_root.mkdir(parents=True, exist_ok=True)
    timestamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    run_dir = Path(mkdtemp(prefix=f'tmpe_run_{timestamp}_', dir=output_root))
    run_id = run_dir.name
    frames = trace['frames']
    frame_fields = tuple(dict.fromkeys(key for row in frames for key in row))

    def indexed_rows(phase=None):
        for index, row in enumerate(frames):
            if phase is None or row['phase'] == phase:
                yield dict(row, run_id=run_id, sample_index=index)

    audit_path = run_dir / 'flight_audit.csv'
    write_csv(audit_path, TIME_FIELDS + frame_fields, indexed_rows())
    if trace.get('physics_mode') == 'strict':
        write_csv(run_dir / 'stage2_strict_physics_mode.csv', TIME_FIELDS + frame_fields, indexed_rows('Phase 2'))
    for phase, filename in PHASE_FILES:
        write_csv(run_dir / filename, TIME_FIELDS + HISTORY_FIELDS, indexed_rows(phase))

    aero_fields = (key for key in frame_fields if key.startswith((
        'aero_', 'wing_', 'fuselage_alpha_', 'rotor_flow_correction_', 'rotor_wing_induction',
        'rotor_advance_ratio_',
    )))
    write_csv(run_dir / 'aerodynamic_lookup.csv', (*TIME_FIELDS, *AERO_FIELDS, *aero_fields), indexed_rows())
    rotor_fields = (key for key in frame_fields if key.startswith((
        'left_', 'right_', 'rotor_', 'hub_geometry_', 'lateral_mast_tilt_', 'mu_', 'c_rf_',
    )))
    write_csv(run_dir / 'rotor_hy.csv', (*TIME_FIELDS, *ROTOR_FIELDS, *rotor_fields), indexed_rows())
    write_csv(run_dir / 'blockers_assumptions_status.csv', TIME_FIELDS + DIAGNOSTIC_FIELDS,
              (diagnostic_row(trace, row) for row in indexed_rows()))
    write_csv(run_dir / 'run_inputs.csv', INPUT_FIELDS, (dict(record, run_id=run_id) for record in inputs))

    if audit_copy is not None:
        audit_copy = Path(audit_copy).expanduser()
        try:
            with audit_path.open('rb') as source, audit_copy.open('xb') as destination:
                copyfileobj(source, destination)
        except OSError as error:
            print(f'Additional flight audit CSV unavailable — {audit_copy} — {error.strerror}', file=sys.stderr)
    return run_dir

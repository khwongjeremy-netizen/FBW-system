"""Preliminary NASA SP-2000-4517 Figure A-12 helicopter-mode preflight."""

import argparse
from pathlib import Path
import runpy
from tempfile import mkdtemp
from textwrap import dedent


ENGINE_DIR = Path(__file__).resolve().parent
FIGURE_URL = 'https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=156'
A31_URL = 'https://rotorcraft.arc.nasa.gov/Publications/files/CR-166537_883.pdf#page=121'
A32_URL = 'https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=100'
CHARACTERISTICS_URL = 'https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=157'
WEIGHT_URL = 'https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=158'
AIR_DATA_URL = 'https://ntrs.nasa.gov/api/citations/19930091914/downloads/19930091914.pdf#page=7'
TARGETS = ((0, 1850), (46, 1000), (66, 1160), (67, 1070), (77, 1290),
           (86, 1510), (90, 1650), (96, 1870), (105, 1990))
NACELLE_DEG = 90
FLAP_DEG = 20
NOMINAL_ROTOR_RPM = 589
DESIGN_WEIGHT_LB = 13000
DENSITY_KG_M3 = 1.225
TEMPERATURE_C = 15
RESULT_FIELDS = (
    'tmpe_calibrated_airspeed_kt', 'tmpe_left_shaft_torque_nm', 'tmpe_right_shaft_torque_nm',
    'tmpe_left_shaft_hp', 'tmpe_right_shaft_hp', 'tmpe_combined_shaft_hp',
    'absolute_error_hp', 'percentage_error_signed', 'absolute_percentage_error',
)


def verify_a31(tmpe, aircraft):
    """Run the existing GTRS software check at its own operating condition."""
    benchmark = tmpe['XV15_TRIM_BENCHMARK']['evaluate_xv15_trim_benchmark']
    return benchmark(
        aircraft, tmpe['XV15RotorInputs'], tmpe['XV15RotorOperatingPoint'],
        tmpe['XV15InPlaneState'], tmpe['calculate_xv15_rotor_flow'],
        tmpe['XV15_LATERAL_MAST_TILT_DEG'], tmpe['XV15_MAST_TILT_SOURCE'],
        blade_inputs=tmpe['xv15_gtrs_blade_inputs'](aircraft), use_report_geometry=True,
        calculate_shaft_power=tmpe['calculate_xv15_shaft_power'],
    )


def audit_trial(tmpe, aircraft, target_kcas):
    """Check operating-state inputs without solving with invented trim controls."""
    tas = target_kcas * 1852 / 3600  # Ideal CAS equals TAS at standard sea level.
    hover = target_kcas == 0
    mast_deg = 90 - NACELLE_DEG
    point = tmpe['XV15RotorOperatingPoint'](
        rpm=NOMINAL_ROTOR_RPM, rpm_source='NASA SP-2000-4517 p. 131, nominal helicopter mode',
        rpm_status=tmpe['ASSUMED_REFERENCE_INPUT'], in_plane_state=tmpe['xv15_gtrs_blade_inputs'](aircraft),
    )
    inputs = tmpe['XV15RotorInputs'](
        'Figure A-12 proposed steady-flight conditions',
        body_velocity_mps=(0, 0, 0) if hover else (None, None, None),
        body_rates_rad_s=(0, 0, 0),
        lateral_mast_tilt_deg=tmpe['XV15_LATERAL_MAST_TILT_DEG'],
        lateral_mast_tilt_source=tmpe['XV15_MAST_TILT_SOURCE'],
        left=point, right=point,
    )
    _, audit, _ = tmpe['calculate_xv15_rotor_flow'](
        inputs, aircraft, mast_deg, None, None, None, DENSITY_KG_M3,
        temperature_c=TEMPERATURE_C, cg_airspeed_mps=tas, in_plane_mode='equation',
    )
    return dict(
        proposed_flight_condition='steady hover' if hover else 'steady level forward flight',
        chart_calibrated_airspeed_kt=target_kcas,
        proposed_tas_mps_isa_sea_level=tas,
        nacelle_deg_both=NACELLE_DEG, mast_deg_both=mast_deg, flap_deg=FLAP_DEG,
        rotor_rpm_nominal_each=NOMINAL_ROTOR_RPM, gross_weight_design_lb=DESIGN_WEIGHT_LB,
        gross_mass_design_kg=DESIGN_WEIGHT_LB * .45359237,
        onboard_fuel_mass_kg=None, onboard_fuel_mass_status='unconfirmed',
        atmosphere_assumed='standard sea level', wind_speed_assumed_mps=0,
        air_density_assumed_kg_m3=DENSITY_KG_M3, temperature_assumed_c=TEMPERATURE_C,
        static_pressure_assumed_pa=101325, body_rates_assumed_rad_s='0, 0, 0',
        lateral_mast_cant_model_deg=inputs.lateral_mast_tilt_deg,
        flaperon_deg=None, hub_height_agl_m=None, trim_pitch_deg=None,
        left_axial_thrust_n=audit['left_rotor_t_n'], right_axial_thrust_n=audit['right_rotor_t_n'],
        left_induced_inflow_reason=audit['left_in_plane_induced_convergence_reason'],
        right_induced_inflow_reason=audit['right_in_plane_induced_convergence_reason'],
        wind_mast_azimuth_reason=audit['left_wind_azimuth_reason'],
        prediction_status='BLOCKED BEFORE POWER EVALUATION',
        missing_condition=('Coupled rotor thrust, inflow, flap and control trim; CG and full force/moment balance; '
                           'hub height/ground-effect state; TMPE calibrated airspeed'),
    )


def plot_targets(destination, rows):
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from matplotlib.figure import Figure

    figure = Figure(figsize=(8.5, 5.0), layout='constrained')
    FigureCanvasAgg(figure)
    axis = figure.subplots()
    figure.suptitle('XV-15 rotor shaft power in helicopter mode', fontsize=17, fontweight='bold')
    axis.set_title('Preliminary  |  NASA SP-2000-4517 Figure A-12  |  90° nacelles, 20° flaps', fontsize=10)
    axis.scatter([row['chart_calibrated_airspeed_kt'] for row in rows],
                 [row['chart_shaft_hp_approx'] for row in rows],
                 label='Supplied Figure A-12 digitization', color='#17678a', s=45, zorder=3)
    axis.text(.025, .06, 'TMPE predictions unavailable (0 of 9 evaluated)', transform=axis.transAxes,
              color='#475569', fontsize=10)
    axis.set(xlabel='Calibrated airspeed (knots)', ylabel='Rotor shaft horsepower (hp)',
             xlim=(-5, 112), ylim=(850, 2150), xticks=range(0, 111, 10))
    axis.grid(color='#dce3e9', linewidth=.8)
    axis.set_axisbelow(True)
    axis.legend(loc='upper center', frameon=False)
    figure.savefig(destination, dpi=175)


def write_report(destination, a31):
    table_rows = []
    for side, result in a31['shaft_power'].items():
        replay = next(row['calculated'] for row in a31['rows']
                      if row['side'] == side and row['quantity'] == 'shaft torque (ft·lbf)')
        power_error = result['shaft_power_shp'] - result['reference_shp']
        table_rows.append(
            f"| {side.title()} | {result['shaft_power_shp']:.3f} / {result['reference_shp']:g} | "
            f"{abs(power_error):.3f} / {result['power_error_pct']:+.2f}% | "
            f"{result['shaft_torque_ft_lbf']:.2f} / {result['reference_torque_ft_lbf']:g} | "
            f"{result['torque_error_pct']:+.2f}% | {replay:.2f} |"
        )
    body = dedent(f'''\
        # Preliminary XV-15 helicopter-mode validation

        **Experimental comparison blocked at all nine targets.** TMPE calculates power and torque for a supplied rotor operating state. It cannot establish the rotor and aircraft trim needed for this comparison and has no calibrated-airspeed output. The CSV records the proposed conditions and the equation-mode input diagnostics. Blank prediction and error cells mean unavailable. The plot shows the nine supplied chart targets. [NASA SP-2000-4517 Figure A-12, printed p. 130]({FIGURE_URL})

        ## A-31 preflight

        The existing CR-166537 run is a GTRS software comparison at 75° nacelle and 40° flap, with an 80 kt true airspeed. The A-32 evaluator calculates lift/inflow and profile-drag power using the supplied axial thrust, reported swashplate controls and steady blade flapping treated as mast-axis angles. It iterates induced inflow with that thrust. Reference shaft power, torque and power coefficient are withheld from the aerodynamic calculation. The existing holdout test verifies that changing those references leaves the calculated power and torque identical. [CR-166537, printed p. A-31]({A31_URL}) · [CR-166536, printed p. A-32]({A32_URL})

        | Rotor | Calculated / reference power (hp) | Absolute power error (hp) / signed error | Calculated / reference torque (ft·lbf) | Signed torque error | Torque from reference hp (ft·lbf) |
        | --- | ---: | ---: | ---: | ---: | ---: |
        {{a31_rows}}

        The mechanical check reproduces the printed torque within its precision. TMPE converts shaft speed with Ω = RPM × 2π/60. The aerodynamic scale Q₆ × Ω′R gives watts, Q = P/Ω gives N·m, and P/745.69987158227 gives mechanical hp. The torque error follows from the power error at fixed RPM. [CR-166536, printed pp. A-20–A-21](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=88)

        The A-31 power audit traced the prior shortfall to the sign of the zero-lift angle used in the blade twist calculation. The deck lists a 1° magnitude, which the twist equation uses as −1° signed incidence. Independent spanwise integration and the GTRSIM hover example verify the sign. With the A-31 thrust supplied, calculated left induced speed is 4.16923 m/s against 4.16896 m/s and blade drag coefficient is 0.0153985 against 0.015399. [CR-166536, printed p. A-15](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=83) · [CR-166535, Figure 5-1](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166535_881.pdf#page=61)

        TMPE's body axes point forward, right and down. A 90° upward nacelle corresponds to a 0° longitudinal mast angle in the rotor equations. The model handles lateral mast cant separately. Power uses local wind-mast angles and rates. Each reported torque is positive for resistance to that rotor's direction of rotation. To compare aircraft-level shaft power, add the two rotors' powers. Figure A-12 labels the ordinate rotor shaft horsepower. The scale and single-engine aircraft power line support the combined-rotor interpretation, but the exact measurement station and summation require confirmation. [Figure A-12]({FIGURE_URL}) · [XV-15 drivetrain and torque ratings](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=150)

        ## Assumptions and source status

        | Quantity | Value or condition | Status and source |
        | --- | --- | --- |
        | Nacelles and flaps | 90° on both nacelles, 20° flap | Published helicopter-mode configuration. Flaperon setting requires confirmation. [Figure A-12]({FIGURE_URL}) |
        | Rotor speed | 589 rpm on both rotors | Published helicopter-mode nominal, unconfirmed per point. [SP-2000-4517, printed p. 131]({CHARACTERISTICS_URL}) |
        | Gross weight | 13,000 lb, equivalent to 5,896.70081 kg at standard gravity | Published design weight, unconfirmed per point. [SP-2000-4517, printed p. 132]({WEIGHT_URL}) |
        | Onboard fuel mass | Unconfirmed for each test point | Figure A-12 gives no test fuel quantity. The proposed gross weight is used directly as total aircraft weight. [Figure A-12]({FIGURE_URL}) |
        | Atmosphere and wind | Standard sea level, 1.225 kg/m³, 15 °C, 101,325 Pa, calm | Proposed scenario. Actual atmospheric conditions and wind are unknown. [U.S. Standard Atmosphere sea-level values](https://ntrs.nasa.gov/api/citations/20060053240/downloads/20060053240.pdf#page=32) |
        | CAS and TAS | Proposed TAS = chart KCAS × 1852/3600 in m/s | Ideal equality at standard sea level. The model audit receives this speed magnitude. Actual test TAS and model-generated CAS are unavailable. [NACA Report 837, Eqs. 1–2]({AIR_DATA_URL}) |
        | Steady state | Hover at 0 KCAS, level forward flight at the other targets, zero body rates | Proposed trim trial. Actual attitude, sideslip, flight path, CG, control positions and height above ground are unknown. |
        | Rotor shaft power | Provisionally both rotors combined | Inferred from the chart and drivetrain context. All nine graph-derived values supplied with the request are comparison targets. [Figure A-12]({FIGURE_URL}) |

        ## Figure A-12 result

        | Points supplied | Points evaluated for power | Pointwise absolute and percentage errors | MAPE | RMSE |
        | ---: | ---: | --- | --- | --- |
        | {len(TARGETS)} | 0 | Unavailable | Unavailable | Unavailable |

        The existing rotor-flow model needs per-rotor axial thrust and steady blade flapping or sufficient controls and equations to resolve them. The strict model lacks the complete force and moment balance needed to determine attitude and per-rotor loads. The forward targets are therefore speed requests with unresolved body-axis airflow. At zero freestream speed the wind-mast model leaves its azimuth and normalized rates undefined, and the hover ground-effect condition requires hub height AGL or a confirmed ground-effect state. The atmosphere assumption supplies neither. A-31 trim inputs and illustrative controller settings were excluded from the Figure A-12 trials.

        No flight-test discrepancy can be quantified from this run. Reopening the flight comparison requires a closed steady-flight model including the hover limit and the test-point records needed to confirm atmosphere, rotor RPM, gross weight and CG, aircraft configuration, flight path, hover height and power measurement basis. SP-2000-4517 cites Arrington et al., NASA CR-177406, as the underlying flight-test report. [SP-2000-4517, reference 65](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=153)

        [Point data and diagnostics](points.csv) · [Figure A-12 target plot](power_vs_airspeed.png)
    ''').replace('{a31_rows}', '\n'.join(table_rows))
    destination.write_text(body, encoding='utf-8')


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-dir', type=Path, default=Path('output'), help='parent directory for audit results')
    args = parser.parse_args(argv)
    tmpe = runpy.run_path(str(ENGINE_DIR / 'tiltrotor_modeling_physics_engine_TMPE.py'))
    aircraft = tmpe['Aircraft']()
    a31 = verify_a31(tmpe, aircraft)
    tmpe['XV15_TRIM_BENCHMARK']['report_a31_shaft_power'](a31['shaft_power'])
    print('\nFigure A-12 power evaluation blocked. Steady rotor/aircraft trim and calibrated airspeed are unavailable.')

    rows = []
    for target_kcas, target_hp in TARGETS:
        trial = audit_trial(tmpe, aircraft, target_kcas)
        rows.append(dict(trial, chart_shaft_hp_approx=target_hp, chart_source=FIGURE_URL,
                         chart_power_basis='combined rotors inferred', **dict.fromkeys(RESULT_FIELDS)))

    output_root = args.output_dir.expanduser().resolve()
    output_root.mkdir(parents=True, exist_ok=True)
    run_dir = Path(mkdtemp(prefix='xv15_figure_a12_', dir=output_root))
    write_csv = runpy.run_path(str(ENGINE_DIR / 'tmpe_run_records.py'))['write_csv']
    write_csv(run_dir / 'points.csv', rows[0], rows)
    plot_targets(run_dir / 'power_vs_airspeed.png', rows)
    write_report(run_dir / 'report.md', a31)
    print(f'Preliminary artifacts saved to {run_dir}')
    return 1


if __name__ == '__main__':
    raise SystemExit(main())

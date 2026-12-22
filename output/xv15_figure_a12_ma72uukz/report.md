# Preliminary XV-15 helicopter-mode validation

**Experimental comparison blocked at all nine targets.** TMPE calculates power and torque for a supplied rotor operating state. It cannot establish the rotor and aircraft trim needed for this comparison and has no calibrated-airspeed output. The candidate aerodynamic power equation also underpredicts the existing A-31 reference. The CSV records the proposed conditions and the equation-mode input diagnostics. Blank prediction and error cells mean unavailable. The plot shows the nine supplied chart targets. [NASA SP-2000-4517 Figure A-12, printed p. 130](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=156)

## A-31 preflight

The existing CR-166537 run is a GTRS software comparison at 75° nacelle and 40° flap, with an 80 kt true airspeed. The A-32 evaluator calculates lift/inflow and profile-drag power using the supplied axial thrust, reported swashplate controls and steady blade flapping treated as mast-axis angles. It iterates induced inflow with that thrust. Reference shaft power, torque and power coefficient are withheld from the aerodynamic calculation. The existing holdout test verifies that changing those references leaves the calculated power and torque identical. [CR-166537, printed p. A-31](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166537_883.pdf#page=121) · [CR-166536, printed p. A-32](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=100)

| Rotor | Calculated / reference power (hp) | Absolute power error (hp) / signed error | Calculated / reference torque (ft·lbf) | Signed torque error | Torque from reference hp (ft·lbf) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Left | 364.313 / 540.4 | 176.087 / -32.58% | 3248.58 / 4819 | -32.59% | 4818.75 |
| Right | 364.313 / 540.4 | 176.087 / -32.58% | 3248.58 / 4819 | -32.59% | 4818.75 |

The mechanical check reproduces the printed torque within its precision. TMPE converts shaft speed with Ω = RPM × 2π/60. The aerodynamic scale Q₆ × Ω′R gives watts, Q = P/Ω gives N·m, and P/745.69987158227 gives mechanical hp. The torque error follows from the power error at fixed RPM. [CR-166536, printed pp. A-20–A-21](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=88)

A separate check with A-31's thrust supplied found close agreement in left induced speed (4.16923 versus 4.16896 m/s) and blade drag coefficient (0.0153985 versus 0.015399). The A-32 term grouping, pitch and flap conventions, and applicability of the empirical profile-drag corrections described in CR-166536 remain unresolved. A-31 supplies total shaft power only, so the shortfall cannot be assigned to the lift/inflow or profile-drag term. [CR-166536, printed p. 13](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=27)

TMPE's body axes point forward, right and down. A 90° upward nacelle corresponds to a 0° longitudinal mast angle in the rotor equations. The model handles lateral mast cant separately. Power uses local wind-mast angles and rates. Each reported torque is positive for resistance to that rotor's direction of rotation. To compare aircraft-level shaft power, add the two rotors' powers. Figure A-12 labels the ordinate rotor shaft horsepower. The scale and single-engine aircraft power line support the combined-rotor interpretation, but the exact measurement station and summation require confirmation. [Figure A-12](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=156) · [XV-15 drivetrain and torque ratings](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=150)

## Assumptions and source status

| Quantity | Value or condition | Status and source |
| --- | --- | --- |
| Nacelles and flaps | 90° on both nacelles, 20° flap | Published helicopter-mode configuration. Flaperon setting requires confirmation. [Figure A-12](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=156) |
| Rotor speed | 589 rpm on both rotors | Published helicopter-mode nominal, unconfirmed per point. [SP-2000-4517, printed p. 131](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=157) |
| Gross weight | 13,000 lb, equivalent to 5,896.70081 kg at standard gravity | Published design weight, unconfirmed per point. [SP-2000-4517, printed p. 132](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=158) |
| Atmosphere and wind | Standard sea level, 1.225 kg/m³, 15 °C, 101,325 Pa, calm | Proposed scenario. Actual atmospheric conditions and wind are unknown. [U.S. Standard Atmosphere sea-level values](https://ntrs.nasa.gov/api/citations/20060053240/downloads/20060053240.pdf#page=32) |
| CAS and TAS | Proposed TAS = chart KCAS × 1852/3600 in m/s | Ideal equality at standard sea level. The model audit receives this speed magnitude. Actual test TAS and model-generated CAS are unavailable. [NACA Report 837, Eqs. 1–2](https://ntrs.nasa.gov/api/citations/19930091914/downloads/19930091914.pdf#page=7) |
| Steady state | Hover at 0 KCAS, level forward flight at the other targets, zero body rates | Proposed trim trial. Actual attitude, sideslip, flight path, CG, control positions and height above ground are unknown. |
| Rotor shaft power | Provisionally both rotors combined | Inferred from the chart and drivetrain context. All nine graph-derived values supplied with the request are comparison targets. [Figure A-12](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=156) |

## Figure A-12 result

| Points supplied | Points evaluated for power | Pointwise absolute and percentage errors | MAPE | RMSE |
| ---: | ---: | --- | --- | --- |
| 9 | 0 | Unavailable | Unavailable | Unavailable |

The existing rotor-flow model needs per-rotor axial thrust and steady blade flapping or sufficient controls and equations to resolve them. The strict model lacks the complete force and moment balance needed to determine attitude and per-rotor loads. The forward targets are therefore speed requests with unresolved body-axis airflow. At zero freestream speed the wind-mast model leaves its azimuth and normalized rates undefined, and the hover ground-effect condition requires hub height AGL or a confirmed ground-effect state. The atmosphere assumption supplies neither. A-31 trim inputs and illustrative controller settings were excluded from the Figure A-12 trials.

No flight-test discrepancy can be quantified from this run. The A-31 shortfall establishes a separate model-verification gap even with supplied rotor trim quantities. Reopening the flight comparison requires a verified power formulation, a closed steady-flight model including the hover limit, and the test-point records needed to confirm atmosphere, rotor RPM, gross weight and CG, aircraft configuration, flight path, hover height and power measurement basis. SP-2000-4517 cites Arrington et al., NASA CR-177406, as the underlying flight-test report. [SP-2000-4517, reference 65](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=153)

[Point data and diagnostics](points.csv) · [Figure A-12 target plot](power_vs_airspeed.png)

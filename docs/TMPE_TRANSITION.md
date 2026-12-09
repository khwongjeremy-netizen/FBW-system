# TMPE nacelle conversion and Phase 2 flight

After Phase 1, the prescribed nacelle conversion ramps the left and right
angles to their targets over 12 seconds by default. Use `--conversion-duration`
to change that time. The conversion carries the Phase 1 ending position and
velocity through unchanged and evaluates only the nacelle angles.

Phase 2 starts at `t = 0` after conversion reaches both targets. It uses the
Phase 1 ending position and velocity unless the flight mode requires or
receives an explicit start. The nacelles hold their targets during flight.
`--transition-duration` sets the requested forward-flight time. Press Enter
at the forward-flight duration prompt to accept 10 seconds.

Without an explicit mode flag, the program asks you to choose a Phase 2 mode.
Answer Yes for strict physics or No for the illustrative planar force demonstration.
Explicit mode flags skip this question. At the interactive start prompt,
choose `inherit` to take the Phase 1 handoff or `enter` to supply any missing
initial values. A CLI height or velocity fills its corresponding value first.

Strict Phase 2 accepts an independent initial state in metres AGL and
heading-level forward/right/up ground velocity in m/s. An unavailable or
illustrative Phase 1 result requires this explicit state for a strict run.
Use `--duration` for the Phase 1 takeoff time. The shared `--dt` defaults to
0.1 seconds, with a shorter final step as needed. These commands prompt
for five environmental inputs. Press Enter at each to accept the defaults.

Run a 12-second prescribed conversion from 75° to 0°, followed by 10 seconds
of prescribed flight at 25 m/s forward and a fixed height of 20 m AGL.

```sh
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' \
  --rotor-model unsupported --duration 5 --conversion-duration 12 --transition-duration 10 \
  --transition-kinematic 25:0:0 --transition-start-height-m 20 \
  --transition-start 75:75 --transition-end 0:0 --transition-pitch-deg 0
```

Run strict diagnostics from the same initial state. With bundled inputs
TMPE completes the prescribed conversion, evaluates the available flow and
loads at Phase 2 `t = 0`, lists the missing prerequisites and retains the
starting flight state.

```sh
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' \
  --rotor-model unsupported --duration 5 --conversion-duration 12 --transition-duration 10 \
  --transition-strict --transition-start-height-m 20 --transition-start-velocity 25:0:0 \
  --transition-start 75:75 --transition-end 0:0 --transition-pitch-deg 0
```

Left and right nacelles ramp from their separate starting values to the
requested final angles. Omitted starting angles use the Phase 1 configuration.
The default final angles are `0:0`. The range 0–90° is a software input range.
Enter a wind FROM bearing of 0° for a headwind in this north-facing example.
`--transition-pitch-deg` holds a nose-up-positive pitch for the airflow
calculation. The pitch input enables the projections independently of
missing installed rotor thrust, in-plane loads, and induced or wake data.

Use `--transition-force-demo` for the optional planar force demonstration.
The demonstration can inherit altitude and velocity from an airborne Phase 1
result, including the illustrative collective fixture. The terminal and audit
CSV label the inherited state and distinguish held, assumed and unavailable
loads. The trajectory is for software testing and XV-15 performance remains
unvalidated.
The legacy `--illustrative-transition` flag selects the software-test wing
coefficients along with the demonstration. Use `--transition-aero constants`
to select just that coefficient source. The `--illustrative-rotor-flow` legacy fixture assumes
`H = Y = 0` per rotor when using USER pitch and CALCULATE airflow. Its
assumptions are visible in the reports. The NASA lookup still requires valid
table coverage.

For the full-duration prescribed demonstration, supply constant velocities
with `--transition-kinematic FORWARD:RIGHT:UP` (m/s). The existing two-component
`FORWARD:UP` form sets the rightward velocity to zero.
`--transition-start-height-m` sets the starting AGL independently of
Phase 1. `--transition-start LEFT:RIGHT` sets the starting nacelle angles in
degrees. In a force-based request, `--transition-start-velocity
FORWARD:RIGHT:UP` supplies initial velocities. For prescribed motion,
`--transition-kinematic` supplies both the starting and constant velocities.
`--transition-pitch-deg`,
`--transition-roll-deg`, and `--transition-heading-deg` prescribe fixed attitude
and heading. The prescribed velocity updates position during Phase 2 with the
nacelles fixed at their targets. Available forces remain diagnostic and
missing fields stay blank.
`--trim-benchmark` runs the separate TR-1195-1 A-31 comparison. See the
[data and assumptions ledger](PHASE2_DATA_AND_ASSUMPTIONS.md) for examples,
normalizations and the outstanding evidence.

Use `--nacelle-schedule 90:90 45:45 0:0` to print additional untimed geometric
samples. Python callers can opt into the two-stage timing with
`simulate_transition(..., conversion_duration_s=12)`.

## Phase 2 pitch modes

Select a mode with `--transition-pitch-mode`. When the flight mode is chosen
interactively and no pitch options are supplied, the prompt defaults to OFF.
Both numeric options are in degrees with nose-up positive.

| Mode | Input and effect |
| --- | --- |
| `user` | `--transition-pitch-deg DEG` supplies the pitch at every step. The existing pitch flag by itself selects USER. |
| `nasa-trim` | Estimates pitch at the initial steady-level HTR XV-15 condition from forward air-relative speed and a common left/right nacelle angle. Interpolation uses only the covered airspeeds at the selected nacelle setting. |
| `fixed-test` | `--transition-fixed-test-pitch-deg DEG` supplies a constant pitch for software tests. Results label that pitch as a software assumption. |
| `off` | Leaves pitch unavailable and blocks pitch-dependent airflow and AoA. Prescribed motion and the constant-coefficient planar demonstration can still run. The legacy user-polar fixture retains its labeled level-pitch approximation when pitch options are omitted entirely. |

With CALCULATE airflow, an available pitch enables the body-axis projection
and fuselage angle of attack. In the heading plane, fuselage AoA is pitch
minus the air-relative flight-path angle. The spatial path uses `atan2(W,U)`
in body axes. Loads derived using prescribed or fixed-test pitch carry the
software assumption. Hub and mast flow still need applicable rate, geometry
and rotor speed inputs. The report identifies the first blocker before listing
the calculations it prevents. Pitch and its source are also recorded in the
audit and checkpoints. See the [pitch evidence and limits](PHASE2_DATA_AND_ASSUMPTIONS.md#phase-2-pitch-evidence).

The chart requires level, heading-aligned air-relative motion and level roll
with zero body rates. A vertically dominated inherited state stops Phase 2
when NASA trim is selected. In an interactive run, enter a forward, level start
state or choose another pitch mode to continue. Inapplicable conditions report
`UNAVAILABLE / INAPPLICABLE`. If a valid initial chart condition changes,
pitch-dependent diagnostics require a prescribed pitch for the new condition.

For a prescribed chart check at approximately 80 kt with nacelles at 75°,
enter 0 m/s wind when prompted. The existing output includes external-flow
diagnostics and leaves unsupported rotor and aircraft loads blank.

```sh
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' \
  --rotor-model unsupported --duration 5 --transition-duration 2 \
  --transition-kinematic 41.16:0:0 --transition-start-height-m 20 \
  --transition-start 75:75 --transition-end 75:75 --transition-pitch-mode nasa-trim
```

Run a Phase 2 smoke test at the prescribed 20 m AGL and 25:0:0 m/s state
with calm wind and a 0° fixed-test pitch. The terminal labels the state and
pitch as software assumptions. The 75° nacelles allow both rotors' hub flow,
μ, λ₀ and ξ to be inspected even when induced inflow, H/Y and CL/CD remain
unavailable.

```sh
printf '\n0\n\n\n\n' | python3 -B 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' \
  --rotor-model prototype-fixed-ct --prototype-ct 0.02 --phase1-duration 10 \
  --conversion-duration 12 --transition-duration 1 --transition-start-height-m 20 \
  --transition-kinematic 25:0:0 --transition-end 75:75 --transition-pitch-mode fixed-test \
  --transition-fixed-test-pitch-deg 0
```

## Phase 2 body-axis air-relative velocity

Use `--transition-body-velocity-mode calculate` or
`--transition-body-velocity-mode skip`. When the flight mode is selected
interactively, the body velocity prompt accepts `calculate`, `skip`, or
Enter for `calculate`. A flight mode selected on the command line defaults
to `calculate` unless you supply the body velocity option. The run summary
shows the selection.

- **CALCULATE** subtracts ambient wind velocity from the aircraft's
  ground-relative velocity in heading-level forward/right/down axes. It
  rotates the result through the selected pitch and roll to obtain
  aircraft air-relative `U`, `V`, and `W` in body forward/right/down axes
  in m/s. Heading defaults to north, omitted roll is treated as level for
  this projection, and the wind input is horizontal. Select a mode with
  an available pitch for the full projection. The wide audit records
  the separate aircraft, wind, and relative velocity inputs, the attitude
  and projection assumptions, and the body-axis results. [NASA CR-166536,
  p. A-7](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=75)
- **SKIP** leaves `U`, `V`, and `W` blank with status `UNAVAILABLE` and
  reason “body-axis air-relative velocity calculation disabled by user.”
  Hub and mast external velocities, advance ratio `μ`, external inflow
  `λ₀`, wind azimuth `ξ`, dependent induced inflow and rotor `H`/`Y`
  are unavailable. The NASA wing correction and airframe loads that
  require body airflow are also unavailable. Individual geometry, shaft
  speed and held axial thrust diagnostics can still be reported. Prescribed
  kinematics continue on the requested clock. The planar force
  demonstration can advance when its held axial thrust and planar wing
  model provide the necessary inputs. The NASA force demonstration requires
  the skipped airflow, and strict physics reports that the skipped airflow
  blocks force-based advancement. Python rotor-flow providers run in
  CALCULATE mode.

Append `--transition-body-velocity-mode skip` to the prescribed example
above to run the same motion with the body-axis airflow fields unavailable.

## Phase 2 body rates

The interactive Phase 2 setup offers fixed or prescribed body rates. When you
specify the flight mode on the command line, body rates default to fixed unless
you supply a rate option. The run summary shows the selected mode and its source.

- **Fixed-rate** with `--transition-body-rate-mode fixed` applies
  `p = q = r = 0 rad/s` for the airflow calculation. The rotor flow uses CG
  air-relative velocity at the hubs because the rotational correction is zero.
  This calculation can proceed without CG-to-hub offsets. The nacelle schedule
  still runs independently.
- **Prescribed-rate** with `--transition-body-rate-mode prescribed` and
  `--transition-body-rates-deg-s P:Q:R` applies constant user inputs in degrees
  per second. `P`, `Q`, and `R` are right-handed body roll, pitch, and yaw rates
  about forward, right, and down. TMPE converts them to rad/s and applies them
  to both rotors at every evaluated step. Supplying the rate triple also selects
  prescribed mode when the mode flag is omitted. For a negative `P`, use
  `--transition-body-rates-deg-s=-1:2:3`.

Prescribed rates correct airflow in CALCULATE mode. The selected attitude is
independent of those rates. Prescribed kinematic position still follows the supplied ground
velocities. The planar force demonstration requires zero legacy initial
motion rates and permits constant prescribed rates as airflow inputs.
Both rate modes are unvalidated as XV-15 flight physics.

The wide audit records rate inputs and their sources, along with body and mast
hub velocities in m/s where available. Prescribed-rate hub calculations require
complete, sourced, signed CG-to-hub offsets for both rotors. With the bundled
inputs those offsets are unavailable. The audit identifies the geometry blocker
and leaves the affected hub results blank. Strict runs can use sourced geometry
through the Python rotor provider described below.

For a demonstration, `--transition-demo-hub-offsets-m LX:LY:LZ:RX:RY:RZ`
supplies constant forward/right/down CG-to-hub offsets in metres for the left
and right rotors in prescribed-rate mode. The reports label this geometry
illustrative and unverified. This command uses synthetic offsets to exercise the
mirrored hub equations during prescribed kinematic flight.

```sh
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' \
  --rotor-model unsupported --duration 5 --transition-duration 10 \
  --transition-kinematic 25:0:0 --transition-start-height-m 20 \
  --transition-start 75:75 --transition-end 0:0 --transition-pitch-deg 0 \
  --transition-body-rate-mode prescribed --transition-body-rates-deg-s=-1:2:3 \
  --transition-demo-hub-offsets-m=0.5:-4:-1:0.5:4:-1
```

The legacy `--transition-start-rates-deg-s P:Q:R` continues to apply rates to
the initial evaluation when used without the new rate options.

## NASA CR-166536 wing-pylon coefficients

The command line defaults to NASA wing-pylon coefficients in every Phase 2
motion mode. The force demonstration needs both available wing coefficients and
the other inputs for its planar force balance. The CSVs hold dimensionless
`C_LWP` and `C_DWP` values. Each row records one source
cell with its NASA table, printed page, mast angle, flap/flaperon pair, Mach
bounds and `alpha_W` in degrees. Equal Mach bounds identify a single Mach
column. Unavailable coefficients are blank. The 20 supplied
screenshots cover pp. B-32–B-51. The lift and drag coefficients come from
Tables 4-I–4-IV, pp. B-34–B-44. The other screenshots cover stability
derivatives, spinner and wake constants, stabilizer downwash, moments and
zero-lift slopes. The report describes wind-tunnel-based coefficients up to
stall and approximations above stall (pp. 26–27).
[Lift CSV](../MY_physics_engine/data%28v.2%29/xv15_wing_pylon_cl_lookup.csv) ·
[Drag CSV](../MY_physics_engine/data%28v.2%29/xv15_wing_pylon_cd_lookup.csv) ·
[NASA CR-166536](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf)

For a short software demonstration with both NASA tables, accept the five
environment defaults at the prompts. This uses illustrative rotor inputs and
a NASA coefficient lookup. Check `WING/AERO STATUS` for the CL and CD source
pages and interpolation details.

```sh
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' \
  --transition-force-demo --transition-aero nasa --illustrative-rotor-flow \
  --rotor-model prototype-fixed-ct --prototype-ct .012 --duration 1 \
  --conversion-duration 2 --transition-duration .5 --transition-pitch-deg 5 \
  --transition-start-height-m 20 --transition-start-velocity 25:0:0 --transition-end 45:45
```

- **Mast angle.** TMPE uses 90° for vertical nacelles and 0° for forward.
  The report's `beta_m` runs in the opposite direction, so
  `beta_m_deg = 90 - nacelle_deg` (p. A-50). Each rotor uses its own angle
  for the hub transform. The NASA wing correction and coefficient lookup
  require a common mast angle. The report calls for interpolation between
  the endpoint mast angles (p. 25). Both endpoint configurations must
  support the query for an interior-angle interpolation. At an endpoint the
  lookup requires CL and CD coverage at that angle.
- **Angle of attack.** TMPE calculates fuselage AoA as `alpha_F = atan2(W,U)`
  from body-axis air-relative velocity. In planar motion this is `pitch − gamma`.
  With no pitch input, fuselage AoA is unavailable on the NASA path. The
  freestream wing AoA subtracts the rotor-flow correction on NASA CR-166536
  p. 25 directly from fuselage AoA. The correction in radians is
  `K_XRW * x_R/W * (C_RFR + C_RFL) / max(mu, 0.15)^2`.
  TMPE uses the left/right mean advance ratio and
  `x_R/W = X_RW0 + beta_m * (X_RW1 + beta_m * X_RW2)` from p. A-70,
  with mast angle in degrees and the constants from p. B-33. The AoA
  subtraction stays in radians. The resulting wing AoA is converted to
  degrees for the table lookup. This angle definition has no
  separate wing-incidence term.
- **Rotor-flow inputs.** Figure A1-1 (p. A-13) distinguishes mast axes from
  wind-mast axes and shows the mirrored rotor conventions. At each NASA
  lookup step, TMPE adds `(p, q, r) × CG_to_hub` to aircraft body
  velocity to obtain each hub velocity in body axes. It then applies the
  corresponding mast-axis transform from pp. A-18–A-19. The audit reports both
  vectors and the input mast angles.
  It computes shaft speed as `Omega = RPM * 2*pi / 60` and corrects it
  for the body rates using p. A-16. Page A-20 uses that corrected speed
  `Omega_prime` for `mu = hypot(U_HM, V_HM) / (Omega_prime * R)`.
  The p. A-38 scan uses the same corrected speed for
  `C_RF = hypot(T, H, Y) / (rho * pi * Omega_prime^2 * R^4)`.
  The rotor aerodynamic model's `C_T = T / DN` (Fig. A1-3, p. A-24)
  uses `DN = rho * pi * Omega_prime^2 * R^4` (pp. A-15, A-20).
  The isolated hover coefficient from CR-177436 uses shaft speed.
  The arithmetic mean of left and right advance ratios is specified on
  p. A-70. Figure A4-2 covers the wake-immersed wing calculation.
  [NASA CR-166536, Appendix A](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=166)
- **Input availability.** The built-in provider uses the 25 ft rotor
  diameter and accepts the design hover setting of 565 RPM from
  `rotor.xml` as the operating speed for both modeled rotors. It uses the
  1° lateral mast tilt from the XV-15 input deck. Strict and explicitly
  prescribed runs require a sourced Phase 2 `T` on each rotor and retain the
  separate Phase 1 thrust diagnostic. The force demonstration can hold the
  Phase 1 axial loads with their original calibration status. The bundled
  rotor models lack the operating inputs for
  [NASA rotor in-plane forces](#nasa-rotor-in-plane-forces). This blocks both
  `C_RF` values and the wing AoA correction. The rotor-flow diagnostic uses
  full ambient relative wind with prescribed pitch and roll, including lateral
  flow. It reports the available CG translation projected along each mast
  axis even when a full hub rate correction is unavailable.
  [NASA CR-166535, Appendix I, p. I-2](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166535_881.pdf)
- **CG-to-hub geometry.** The `hub_left_*` and `hub_right_*` fields in
  `geometry.xml` describe the conversion tilt-axis centerline in the
  aircraft datum. The same file's `candidate_cg_*` fields are unverified,
  and `mass.xml` gives the nominal CG fuselage station. Prescribed-rate hub
  velocities require left and right hub-center offsets from the same
  aircraft CG in meters, using forward/right/down body axes at the current
  mast angles. The NASA shaft-pivot construction also works when matched
  CG and shaft-pivot station, butt line and waterline coordinates and the
  shaft-pivot-to-hub mast length are available. The built-in model leaves
  these offsets blank. Fixed-rate airflow uses the zero-rate equations without
  these offsets.
- **Illustrative rotor flow.** `--illustrative-rotor-flow` opts into a
  zero in-plane force assumption of `H = Y = 0` on each rotor. The
  correction, lookup, and resulting loads are labeled
  **ILLUSTRATIVE / UNVALIDATED**. Force integration needs prescribed pitch,
  a demonstration start, axial thrust and table coverage at each evaluated step.
- **Flaps and Mach.** `--transition-flaps FLAP:FLAPERON` holds one setting
  for the run. The default is `40:25`. The other available settings are
  `0:0`, `20:12.5`, and `75:47` (p. A-133). The lookup matches the flap pair
  and uses airspeed divided by
  `sqrt(1.4 * 287.05 * (temperature_C + 273.15))` for Mach. It matches the
  actual Mach to a printed interval or exact Mach column. It neither
  interpolates across Mach or flap settings nor extrapolates across AoA.
- **Reference area.** The report scales freestream loads by
  `S_WFS = S_W - S_iWL - S_iWR` (p. A-70). At report mast angles above 30°,
  p. A-60 assigns zero immersed area and the calculations use 181 ft²
  (16.81545024 m²). At lower mast angles the strict path requires the actual
  wake footprint. The illustrative opt-in uses the full area in its planar fixture.
  [NASA CR-166536](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf) · [NASA TM-4448](https://ntrs.nasa.gov/api/citations/19930013297/downloads/19930013297.pdf)

Python callers can pass `rotor_flow_provider(state, environment)` to
`simulate_transition()`. Return a sourced `XV15RotorInputs` with signed
body velocity in m/s, body rates in rad/s, lateral mast tilt in degrees,
and a left and right `XV15RotorOperatingPoint` with RPM and forces in
newtons. For each rotor, `left_hub_offset_body_m` and
`right_hub_offset_body_m` accept signed forward/right/down offsets from the
aircraft CG at the current mast angle. Cite their basis with
`left_hub_offset_source` and `right_hub_offset_source`. The interface also accepts the
report's mirrored `LXH, LYH, LZH` lever terms in meters for symmetric
geometry, or matched CG and right shaft-pivot datums and mast length
through `XV15RotorHubGeometry`. The hook also accepts previously resolved
`XV15RotorFlow` values and identifies them as externally supplied in the audit.
Pass `force_demonstration=False` for explicit strict behavior or `True` for
the planar demonstration. Omitting the argument preserves legacy Python
call behavior, including legacy Phase 1 handoff and axial fixture use.

### NASA rotor in-plane forces

`--phase2-hy-mode equation` selects the CR-166536 force equations at each
Phase 2 evaluation. This is the usual CLI default. Computed run inputs and
report-backed model data are reused. The audit identifies each unavailable
operating input by name, units, and report page. Arbitrary operating controls,
flapping, and the A-30 H-bar coefficient still need support from the caller.

`--phase2-hy-mode illustrative` (also `--phase2-illustrative-hy`) opts into a
separate software-test calculation using the same equation form. It fills
only unresolved operating fields with the defaults below, uses held Phase 1
thrust, and marks the results `ILLUSTRATIVE / UNVALIDATED`. It requires
computable airflow and accepts an explicit fixed-test pitch. The terminal and
CSV show each default used with the source `TMPE software-test assumption`.
The mode has no input-file requirement.

`--phase2-hy-mode a31-reference` displays the fixed GTRS trim case under
`NASA-REPORTED REFERENCE`. Each rotor has H = 147.18 lbf (654.689 N) and
Y = 29.77 lbf (132.424 N) in its local mast axes. Printed thrust is
4,520.48 lbf on the left and 4,520.47 lbf on the right. The case is
80.01 kt calibrated (80 kt true), 13,000 lb, and 5,000 ft MSL in level
flight with 75° nacelle, 15° mast, 589 rpm on both sides, 40° flap, 25°
flaperon and 0.655° fuselage angle of attack. When paired with a run, the
reference is displayed in dedicated `a31_reference_*` audit fields and the
run conditions are checked for a match. MSL altitude uses ground elevation
plus AGL height. Equation loads use the inputs at the evaluated run condition.
[NASA CR-166537, TR-1195-1 p. A-31](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166537_883.pdf#page=121)

Python callers select the same modes with `hy_mode='equation'`, `hy_mode='illustrative'`, or
`hy_mode='a31-reference'`. Pass `allow_illustrative_hy=True` to opt into the
equation assumptions. Older calls that omit both keywords retain the
legacy supplied-force and wing-fixture behavior.

The simplified run holds the `rotor.xml` design hover speed of 565 rpm
through Phase 2 and labels it `XML-SOURCED / HELD FIXED`. `Omega` is the
shaft speed in rad/s. Appendix A p. A-16 uses body rates and each rotor's
mast angle to obtain effective speed `Omega_prime`. Fixed-rate airflow gives
`Omega_prime = Omega`. The hub transform on pp. A-18–A-19 applies the left
and right signs in their local frames. Prescribed-rate hub velocities require
sourced signed CG-to-hub offsets for both rotors.
[NASA CR-166536, Appendix A](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=166)

The effective tip speed `Omega_prime * R` normalizes wind-mast rates,
advance ratio `mu = hypot(U_HM, V_HM) / (Omega_prime * R)`, and axial inflow
`lambda_0 = -W_HM / (Omega_prime * R)`. The wind azimuth is
`xi = atan2(V_HM, U_HM)` in radians for nonzero mast-plane speed. If that
speed is zero, `mu` is zero when the effective tip speed is available, and
`xi` stays blank because the flow has no in-plane direction. Page A-21
rotates the supplied local `A1` and `B1` cyclic angles using `xi`.
[NASA CR-166536, pp. A-16–A-21](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=166)

The rotational-only hover reference is `Omega * R / sound_speed`. Convert RPM
to `Omega` in rad/s with `2*pi/60` and rotor diameter from feet to radius in
metres with `0.3048/2`. The combined tip-Mach estimate uses CG airspeed
`V_T` and the report's mast angle `beta_m = 90° − nacelle angle`. At 0° mast
the two speeds add. At 90° mast they combine in quadrature. The temperature-based
sound speed uses `sqrt(1.4 * 287.05 * T_K)` in m/s for calorically perfect dry air,
with `T_K = T_C + 273.15`. The wide CSV records each rotor's rotational-only value in
`rotor_rotational_tip_mach` and the combined estimate used by the blade equations in
`rotor_tip_mach`.
[NASA CR-166536, p. A-21](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf) ·
[NASA Glenn, Speed of Sound](https://www.grc.nasa.gov/www/BGH/sound.html)

```text
M_TIP = sqrt(V_T² + (Omega_prime * R)² + 2 * V_T * Omega_prime * R * cos(beta_m)) / sound_speed
DN    = rho * pi * R² * (Omega_prime * R)²
a_R   = (a0 + mu * (a1 - a2 * mu)) / sqrt(1 - (0.75 * M_TIP)² * sin(beta_m))
Q6    = 0.5 * sigma * a_R * DN
```

`DN` and `Q6` are in newtons. Both use effective speed. Section 9 on
pp. A-30–A-31 evaluates the separate wind-mast forces `H_bar` and `Y_bar`.
Section 10 on p. A-31 resolves them into mast axes at that rotor's azimuth.
[NASA CR-166536, pp. A-20–A-31](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=166)

```text
H = H_bar * cos(xi) + Y_bar * sin(xi)
Y = -H_bar * sin(xi) + Y_bar * cos(xi)
```

Each rotated force requires only the intermediate terms with nonzero
rotation coefficients. For example, an exact `xi = 0` permits `Y` from
`Y_bar` even with `H_bar` unavailable. Page A-30 prints a single C with
subscript `1R` multiplying the negative product of total inflow and
`(3/2 * a_bar1 − p_hat)`. Section 9 substitutes `L` for the left rotor.
The same page uses `CC₁R` for the separately defined A-21 blade-pitch
constant. The definition and numeric value of `C₁R/L` remain unresolved.
Providers can supply an independently established per-rotor value through `h_inflow_c1_per_rotor` in
`XV15InPlaneState`. Use `h_lambda_coefficient` as a practice candidate only
with the illustrative opt-in. Equation mode uses the evaluated force
equations for H and Y. The resultant `C_RF` requires `T`, `H`, `Y`, density,
radius, and effective rotor speed (p. A-38). Thrust-dependent calculations from
illustrative or assumed thrust carry an illustrative, unvalidated status.
[NASA CR-166536, pp. A-30–A-31](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=98).

Attach a sourced `XV15InPlaneState` to `XV15RotorOperatingPoint.in_plane_state`
for each rotor. Provide the input citations in `source` and describe any
assumptions in `assumptions`. Existing sourced operating values take precedence
over values derived from raw inputs.

| Operating value | Provider fields and dependencies |
| --- | --- |
| Effective lift slope `a_R` and force scale `Q6` | Supply `lift_slope_per_rad` or the report's average lift coefficients `blade_lift_a0`, `blade_lift_a1`, and `blade_lift_a2`. The derivation also needs `mu`, `M_TIP`, and the mast angle. `Q6` needs the selected slope, `DN`, and geometric solidity. |
| Blade-pitch constants `CSn` and `CCn` | Supply the required operating constants, or `root_collective_rad` and sourced twist terms or twist stations. Root collective uses the report's datum. The CLI pilot collective has no verified root-collective mapping. |
| Profile drag factor `Cdf` | Supply `profile_drag_factor` or all three `blade_drag_delta*` values and `cdmax`, `cdalph`, `cdlim`, `cdmach`, and `cdfact`. The p. A-22 calculation also uses `M_TIP`, blade count, and `alpha_r = 7 * (T / DN) / (sigma * a_R)`. |
| Operating coning angle | Supply `coning_rad` or calculate it from per-rotor thrust, radius, blade count, precone, blade inertia, effective speed Ω′ and `K_HUB` on p. A-22. `TW34` is the 34.525° twist at 0.75R and enters the flapping equations. |
| Induced inflow `lambda_i` | Supply a sourced operating value, or iterate using `T`, `DN`, `mu`, `lambda_0`, `B`, `G`, `WASHOUT`, `X_SS` and `X_SF`. `WASHOUT` cancels exactly when `G = 1`. Total inflow is `lambda_0 + lambda_i`. |
| Wind-mast flapping `a_bar1`, `b_bar1` | Supply both current angles, or supply the flapping matrices, forcing vector, prior angles and step size. The runtime can derive the A-26 stiffness matrix from the current state and a sourced flapping spring. The A-28 step solves `C x_dot = B - A x` and integrates with backward Euler at frozen coefficients. The A-29 transform reports mast-axis flap angles. H/Y use the wind-mast flap angles. |

### H/Y source audit

Only NASA CR-166536 and CR-166537 were used for the H/Y extraction.
The data files preserve the printed values and units, with calculated
conversions and unresolved entries recorded explicitly.

- [Blade inputs and geometry](../MY_physics_engine/data(v.2)/xv15_hy_blade.csv)
  includes profile-drag coefficients, tip loss, and the 0.75R twist. The
  report-only trim diagnostic uses the radius calculated from advancing
  tip speed, shaft RPM, true airspeed and mast angle.
- [Inflow inputs](../MY_physics_engine/data(v.2)/xv15_hy_inflow.csv)
  includes the reported ground-effect fit and iteration constants.
- [80-kt trim benchmark](../MY_physics_engine/data(v.2)/xv15_hy_trim_benchmark.csv)
  includes the reported controls and per-rotor loads. The A-31 condition
  is 80.00 kt true and 80.01 kt calibrated, 13,000 lb, 5,000 ft, 75° nacelle,
  15° mast, 589 rpm, 40°/25° flaps and 0.655° angle of attack.
  Per-rotor targets are left/right thrust 4520.48/4520.47 lbf,
  H 147.18 lbf, Y 29.77 lbf, Cₜ 0.006518 and Cᴅ 0.015399.
  The benchmark passes the printed operating condition and swashplate angles to the
  solver and computes normalization checks in the comparison table.

| Status | Fields and units | Printed source | Runtime |
| --- | --- | --- | --- |
| Calculated | `<side>_hub_{u,v,w}_mast_mps` (m/s), `mu_<side>` (dimensionless), `<side>_in_plane_lambda_zero` (dimensionless), and `<side>_wind_azimuth_rad` (rad) | CR-166536 A-16–A-20 | The audit checks each velocity component and the value and status of each ratio and angle. Shaft RPM, attitude, mast angles, and body rates come from the run. |
| Calculated | `<side>_wind_mast_p_hat`, `<side>_wind_mast_q_hat` (dimensionless) and `<side>_in_plane_{lateral,longitudinal}_cyclic_wind_rad` (rad) | CR-166536 A-16–A-17, A-21 | The evaluator rotates the body rates and supplied mast cyclic to the local wind-mast frame. |
| Calculated | `TW1n`–`TW4n`, `CS0`–`CS2`, `CC1`–`CC2`, dimensionless | CR-166536 A-14–A-15, A-21 | `calculate_blade_twist_terms` integrates the span segments. `calculate_xv15_blade_performance` combines `(TW1n−TW3n, TW2n+TW4n)` with each rotor's root collective to form the sine and cosine constants. |
| Calculated | `DN`, `Q6` in lbf in the report and N in TMPE. `mu`, `lambda_0`, `Cdf` dimensionless. | CR-166536 A-15–A-22 | `calculate_xv15_rotor_flow` transforms local hub airflow. `calculate_xv15_blade_performance` applies the effective lift slope and profile drag. The negative CDRISE at CR-166537 A-31 confirms subtracting the printed positive onset Mach. |
| Calculated | `lambda_i`, `lambda`, `G`, `WASHOUT`, `X_SS`, `X_SF` dimensionless. `w_i` in ft/s and m/s. | CR-166536 A-20, A-23–A-25, B-17–B-20. CR-166537 16. | `resolve_xv15_induced_inflow` uses the scanned A-24 Fig. A1-3 inner iteration for supplied thrust. The denominator numerator follows Fig. A1-3's positive `(8/3) λ abs(λ)` term. The p. 13 presentation differs. The A-25 coupled thrust iteration remains outside the held-thrust calculation. |
| Calculated | Local inflow distribution `K_R/L`, dimensionless | CR-166536 A-29 | `calculate_xv15_inflow_distribution` blends by fuselage sideslip below `MUL0`, adds the `KMU2` slope up to `MUH1`, and holds the upper value. Breakpoint values use the common limit of adjacent branches. |
| Calculated | Coning and first-harmonic flap angles, rad. Flap rates, rad/s. Stiffness matrix, N·m/rad in TMPE. | CR-166536 A-22, A-26–A-29 | `calculate_xv15_blade_performance` evaluates coning with inputs. `calculate_xv15_flapping_a_matrix` and `resolve_xv15_flapping` handle the matrix, integration, and mast transform. |
| Calculated | Wind-mast and mast-axis H/Y, lbf in the report and N in TMPE | CR-166536 A-10, A-13, A-30–A-31 | `calculate_xv15_in_plane_forces` uses the right equations with local R/L inputs and the same signed rotation per rotor. Body projection uses the mirrored mast bases in `calculate_xv15_rotor_flow`. Positive H is aft at helicopter mast incidence. The local Y directions mirror across the aircraft centerline. |
| Reported | Swashplate `θ0=42.6151°`, `B1=1.5568°`, `A1=0.0000°` per rotor. Governor pitch `1.717°`. | CR-166537 A-31. CR-166536 A-7–A-8, A-21, A-131–A-132 define the controls. | `evaluate_xv15_trim_benchmark` uses the swashplate angles. `calculate_xv15_in_plane_forces` rotates the cyclic angles by local wind azimuth. The governor contribution belongs to the printed collective angle. |
| **UNRESOLVED** | `h_inflow_c1_per_rotor` (C₁R/L), dimensionless | CR-166536 A-30 | The scan verifies the symbol and its place in H-bar. Its definition and operating value remain unavailable in the two reports. |
| Reported model data | Blade count, radius, reference chord, signed δ₃, lateral mast cant, precone, lift/drag coefficients, blade inertia, springs, and geometric twist stations | CR-166536 B-16–B-17, equation definitions in A-8–A-9 and A-14–A-22 | The blade CSV maps each number to TMPE and preserves printed units. Calculating `CS0`–`CS2`, `CC1`, and `CC2` from the twist geometry also requires the active aerodynamic segment limit and matched root collective. |
| Reported model data | `MUL0`, `MUH1`, `KMU1`, `KMU2`, `KMUSF`, dimensionless. `GEWASH`, s/ft. `SFWASH`, ft/s. Interference table knots, dimensionless. | CR-166536 B-17–B-20, Tables 1-II and 1-III | The inflow and blade CSVs retain the printed values. Computed inflow uses hub height and the flow and thrust at the run condition. |
| **UNRESOLVED** | Forcing vector, N·m. Dynamic C matrix, N·m·s/rad. Prior wind-mast flap angles, rad, and integration step, s. | CR-166536 A-22, A-26–A-28. CR-166537 A-31. | Indexed A-27–A-28 exponents and brackets are ambiguous. Runtime integration requires supplied dynamic coefficients and prior state. The trim output is one steady operating point. |

Additional existing sources include `rotor.xml` and its NASA TM-X-62407
design-geometry and 565 RPM hover input, and the previously cited
CR-166535 GTRSIM deck. Phase 2's held design RPM is a software choice for
airflow diagnostics. The report benchmark uses its own operating RPM.
[NASA CR-166536, pp. B-16–B-20](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=366) · [NASA TM-X-62407](https://ntrs.nasa.gov/citations/19750016648) · [NASA CR-166535](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166535_881.pdf)

### Alternate coefficient inputs

Select `--transition-aero constants` for the software-test constants CL = 0.50
and CD = 0.08, with lift applied upward and drag backward. Select
`--transition-polar path/to/wing.csv` for a fixed wing polar with the header
`alpha_deg,cl,cd`. A CSV needs at least two finite rows with strictly
increasing AoA in degrees and nonnegative CD. Its dimensionless coefficients
use the XML wing area and a geometric AoA approximation with wing incidence.
With prescribed pitch the approximation uses `pitch + incidence - gamma`.
Without pitch, this user-polar path labels its level-attitude assumption.
TMPE labels supplied tables
USER-SUPPLIED / UNVALIDATED and records any `--polar-source` attribution.
These two alternate inputs are mutually exclusive. The flap setting flag
applies to the NASA model.

### Hand-calculated H/Y inputs

Use `--phase2-hy-inputs FILE` with `--phase2-hy-mode equation` to add
operating values for a matched condition. The root object requires `source`,
`condition` and `rotors`. Set `source` to a worksheet or report identifier
with page, table or calculation details. Identify software-test assumptions
explicitly in this string. TMPE records that attribution with the supplied
values and labels them `ASSUMED / REFERENCE CONDITION`.

The `condition` object needs at least one check. Include the runtime settings
on which each supplied value depends. The solver computes body and hub flow,
μ, λ₀ and ξ from the run. Use the following names inside `condition`.

| Field | Units and convention |
| --- | --- |
| `body_velocity_mps` | `[U, V, W]` in m/s, air-relative body axes, positive forward, right and down |
| `body_rates_rad_s` | `[p, q, r]` in rad/s |
| `mast_angles_deg` | `[left, right]` in degrees, `90° − nacelle angle` |
| `air_density_kg_m3`, `temperature_c` | kg/m³ and °C |
| `height_agl_m`, `altitude_msl_m`, `mass_kg` | Aircraft height above ground and altitude above sea level, both in m, and aircraft mass in kg |
| `flap_deg`, `flaperon_deg` | Degrees for the selected wing configuration |

The `rotors` object accepts `left`, `right` or both. Each configured side
can contain `rpm`, `thrust_n`, `operating` and `blade_configuration`.
Individual fields are optional in the file because TMPE can derive or reuse
some inputs. The table gives the dependencies and source for each supported
field. All page numbers refer to CR-166536 unless marked otherwise.

| Per-rotor field under `rotors.<side>` | Units | Applicability and source |
| --- | --- | --- |
| `rpm`, `thrust_n` | rpm, N | Shaft speed and local axial thrust at the same state. Thrust supports normalization, coning and the held-thrust inflow solve on pp. A-16, A-20, A-22–A-24. Supply measured or calculated operating loads for the matched rotor. |
| `operating.lift_slope_per_rad`, `operating.profile_drag_factor` | rad⁻¹, dimensionless | Effective lift slope and `Cdf` for the current hub flow, rotor speed and blade performance. These can be derived from the blade coefficients on pp. A-20–A-22 and B-17. |
| `operating.cs0`, `cs1`, `cs2`, `cc1`, `cc2` | Dimensionless | Place all five keys inside `operating` if supplying direct blade-pitch constants. Alternatively derive them from active twist and the same root collective on pp. A-14–A-15, A-21. |
| `operating.root_collective_rad`, `lateral_cyclic_mast_rad`, `longitudinal_cyclic_mast_rad` | rad | Place all keys inside `operating`. Supply operating root collective and mast-axis A₁ and B₁ at the same rotor condition. TMPE applies the wind-mast cyclic rotation on p. A-21. The pilot collective input has no verified conversion to the root datum. |
| `operating.induced_inflow`, `inflow_distribution` | Dimensionless | Place both keys inside `operating`. Local λᵢ and K for the same inflow state. λᵢ may be solved from thrust and flow on pp. A-23–A-24. K may be derived from μ, sideslip and the B-17 coefficients using p. A-29. |
| `operating.ground_effect_factor`, `washout`, `side_by_side_factor`, `tandem_factor`, `hub_height_agl_m` | Dimensionless except height in m | Place all keys inside `operating`. Corrections for the same hub clearance and both rotors' geometry and flight condition. See Fig. A1-2, pp. B-17–B-20 and CR-166537 p. 16. Use effective hub clearance above ground for the ground-effect term. |
| `operating.coning_rad`, `longitudinal_flap_rad`, `lateral_flap_rad` | rad | Place all keys inside `operating`. Use operating coning and the two first-harmonic wind-mast angles `[ā₁, b̄₁]`. Coning can be derived on p. A-22. Supply current flapping or use the integration inputs from pp. A-26–A-28. |
| `operating.flapping_c_matrix`, `flapping_a_matrix`, `flapping_spring_nm_per_rad` | N·m·s/rad, N·m/rad, N·m/rad | Place all keys inside `operating`. Dynamic C and stiffness A each use four row-major entries. Supply operating matrices on pp. A-26–A-28. The spring can support derivation of A. |
| `operating.flapping_forcing_nm`, `flapping_prior_rad`, `flapping_step_s` | N·m, rad, s | Place all keys inside `operating`. Provide the operating two-term forcing vector, prior `[ā₁, b̄₁]` pair and positive integration step for the same update on pp. A-26–A-28. |
| `operating.h_inflow_c1_per_rotor` | Dimensionless | Signed coefficient for the A-30 H-bar inflow term at the same operating condition. A-30 establishes its place in the equation. The report's definition and value remain unresolved. Leave unavailable without independent support. |
| `blade_configuration.tip_loss_factor`, `inflow_distribution_coefficients` | Dimensionless | Place both keys inside `blade_configuration`. B and `[MUL0, MUH1, KMU1, KMU2, KMUSF]` apply to the selected rotor blade and rotor model. See pp. A-24, A-29 and B-17. |
| `blade_configuration.twist_terms_n0` through `twist_terms_n3` | Dimensionless | Four terms `[TW1n, TW2n, TW3n, TW4n]` per radial integration order for the active blade span. See pp. A-14–A-15. |
| `blade_configuration.twist_stations`, `twist_active_segments` | `[r/R, pitch_rad]` pairs or integer count | Place either key inside `blade_configuration`. Provide stations in descending order from `r/R = 1` to the aerodynamic cutout, or use the B-16 profile with an active segment count of 1–10. The active aerodynamic span follows p. A-15. |
| `blade_configuration.rotor_center_pitch_rad`, `zero_lift_angle_rad`, `tw34_rad`, `precone_rad` | rad | Place all keys inside `blade_configuration`. Blade center pitch and zero-lift angle support twist integration. `tw34_rad` is the twist at 0.75R. `precone_rad` is the fixed precone for the selected rotor. See pp. A-9, A-15, A-22 and B-16–B-17. |
| `blade_configuration.blade_lift_a0`, `blade_lift_a1`, `blade_lift_a2` | rad⁻¹ | Place all keys inside `blade_configuration`. Average lift-slope polynomial coefficients for the selected blade, pp. A-20 and B-17. |
| `blade_configuration.blade_drag_delta0`, `blade_drag_delta1_per_rad`, `blade_drag_delta2_per_rad2`, `cdmax`, `cdalph`, `cdlim`, `cdmach`, `cdfact` | rad⁻¹ for δ₁, rad⁻² for δ₂, dimensionless for the other fields | Place all keys inside `blade_configuration`. Profile-drag polynomial and Mach correction inputs for the selected blade, pp. A-9, A-22 and B-17. CR-166537 p. A-31 prints the drag-rise result at its trim point. |
| `blade_configuration.blade_flapping_inertia_kg_m2`, `coning_hub_spring_nm_per_rad` | kg·m², N·m/rad | Place both keys inside `blade_configuration`. Blade inertia and hub coning spring for the same rotor, pp. A-8, A-22 and B-17. |

[CR-166536, Appendix A and XV-15 Appendix B inputs](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf) · [CR-166537, p. A-31](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166537_883.pdf#page=121) · [TMPE blade data and provenance](../MY_physics_engine/data(v.2)/xv15_hy_blade.csv) · [TMPE inflow data and provenance](../MY_physics_engine/data(v.2)/xv15_hy_inflow.csv)

TMPE checks every declared condition at each step using a numeric tolerance
of `1e-6` absolute or relative. It also checks existing sourced rotor inputs
against the reference. At a match, the file can supply RPM and thrust when the
engine has only the held design RPM or an illustrative or missing thrust input.
The terminal and audit show the match and `ASSUMED` provenance. The H/Y equations
still require the rest of their operating inputs. During strict or prescribed
flight, computed loads are diagnostic. The planar force demonstration can use
the assumed loads when its own force balance is available.

### Illustrative H/Y defaults

The fallback uses these per-rotor values only where the corresponding input
is unavailable. Each applied value is a `TMPE software-test assumption`
with status `ILLUSTRATIVE / UNVALIDATED`.

| Fields | Defaults |
| --- | --- |
| `h_inflow_c1_per_rotor`, dimensionless | 0.15 |
| `cs0`, `cs1`, `cs2`, `cc1`, `cc2`, dimensionless | 0.4, 0.25, 0.2, 0.15, 0.10 |
| `lateral_cyclic_mast_rad`, `longitudinal_cyclic_mast_rad` | 0 rad each |
| `longitudinal_flap_rad`, `lateral_flap_rad`, `coning_rad` | 0.02, 0.01, 0.03 rad |
| `induced_inflow`, `inflow_distribution`, `profile_drag_factor`, dimensionless | 0.08, 1.0, 0.02 |
| `lift_slope_per_rad` | 5.0 rad⁻¹ |

Run the fixed NASA reference from the repository root.

```sh
./.venv/bin/python 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' --phase2-hy-mode a31-reference
```

Run illustrative H/Y on the 10-second fixed-CT handoff with zero fixed-test
pitch and the default environmental answers. Conversion holds the handoff
position and velocity. The wing lookup independently applies its own coverage
checks.

```sh
printf '\n\n\n\n\n' | ./.venv/bin/python 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' --rotor-model prototype-fixed-ct --prototype-ct 0.02 --duration 10 --transition-duration 0.2 --transition-force-demo --transition-fixed-test-pitch-deg 0 --phase2-hy-mode illustrative --transition-audit /tmp/tmpe-hy-demo.csv
```

## Data availability

| Input or result | Basis or blocker |
| --- | --- |
| Design gross mass, weight, wing geometry, nacelle setting | Existing XML. The program converts gross weight in pounds to mass in kg and calculates weight using standard gravity. [NASA TM-81244](https://ntrs.nasa.gov/api/citations/19810001546/downloads/19810001546.pdf) documents the design gross weight and nacelle convention. |
| Wing-pylon CL/CD | NASA CR-166536 Appendix B Tables 4-I–4-IV supply the default coefficients. The lookup requires compatible AoA, mast angle, flap setting and Mach coverage for both coefficients. |
| Actual rotor thrust, power and collective calibration | The shipped collective calibration lacks matched pitch/thrust data and reference conditions. Design RPM, diameter and engine rating do not establish mast power or a takeoff/conversion thrust law. [NASA TM-86833](https://ntrs.nasa.gov/citations/19860005773) is a full-scale hover-test data lead with a different scope from conversion. |
| Additional loads and attitude | Pitch is prescribed for body-axis velocity and AoA. Attitude dynamics, wake-immersed wing loads, and other airframe loads are outside the modeled force balance. |
| Air density, temperature and elevation | The entered density is held constant and used for dynamic pressure and prototype rotor thrust. The NASA lookup also holds the entered temperature constant to compute Mach. Ground elevation MSL is displayed as context. |


## Planar force demonstration

The inertial plane follows the fixed heading, which defaults to north.
Forward, up, and nose-up pitch are positive. The wind-FROM bearing is
clockwise from north and the entered wind is horizontal. The legacy planar
force calculation uses the along-heading component of that wind.

Subtract wind from ground velocity to get planar air-relative forward
and up components. The flight-path angle is `atan2(air_up, air_forward)`.
For nose-up-positive pitch `theta`, the north-facing plane gives NASA body
`U = air_forward*cos(theta) + air_up*sin(theta)` and
`W = air_forward*sin(theta) - air_up*cos(theta)`. Body `U`, `V` and `W`
point forward, right and down. The NASA lookup uses rotor-corrected wing AoA.
The CSV path uses geometric AoA with positive incidence for leading-edge-up
mounting. Both area inputs convert from ft² to m² using 0.09290304 m²/ft².

```text
q = 0.5 rho V²
L = q S CL
D = q S CD
wing_forward = -L sin(gamma) - D cos(gamma)
wing_up      =  L cos(gamma) - D sin(gamma)
rotor_forward = T cos(nacelle)
rotor_up      = T sin(nacelle)
net_forward = left_forward + right_forward + wing_forward
net_up = left_up + right_up + wing_up - mass g
a = net_force / mass
position_next = position + velocity dt + 0.5 a dt²
velocity_next = velocity + a dt
```

At each step, the legacy constant or user-polar fixture uses the original
planar projection of the retained Phase 1 thrust. The NASA illustrative
rotor-flow option instead uses the mast force transform with its explicit
in-plane assumptions. The user polar and NASA demonstrator resolve lift and
drag through the indicated flight-path projection. The constant-coefficient
fixture uses `wing_forward = −D` and `wing_up = L` directly. The planar
integrator applies constant acceleration over each step and stops at first
ground contact. The body-axis diagnostics include available component loads
and CG moment terms. The wide audit marks complete aircraft totals unavailable
wherever coverage is incomplete.

## Audit

The default terminal report shows stage times, conversion and flight
checkpoints, rotor and wing status, model limits, and CSV paths. The
conversion table shows elapsed conversion time and both nacelle angles at
the start, near 2.5-second intervals on the shared timestep, and at the end.
The report identifies the first missing prerequisite and reports the
remaining blockers by subsystem. It also reports
the availability of body forward, right and down forces and operating-CG
roll, pitch and yaw moments. Use `--verbose` for the longer report and force
equations, or `--diagnostics` for XML sources and input diagnostics. Conversion
completion is reported even when missing inputs block Phase 2 motion.

The full audit uses a unique `output/stage2_audit_*.csv` in the working
directory. Use `--transition-audit` to provide a new file path. The audit
keeps every evaluation and its motion, loads, model assumptions, individual
sources, and missing-input reasons. The existing audit and checkpoint CSVs
also record conversion status, duration and the held-state assumption.
`phase2_time_s` counts from the flight start. `simulation_time_s` includes the
elapsed Phase 1 time and completed conversion time. The audit includes the
body-axis and mast-axis details behind the NASA rotor-flow lookup and records
the selected TMPE rotor coefficient and the CR-177436 hover estimate as
separate fields.

Companion files use fixed names inside a sibling `<audit_stem>_reports/`
directory. Phase 2 checkpoints match the console at the start, every 2.5 s,
and the end, sampled from the nearest evaluated timesteps.
If the audit path cannot be opened, TMPE attempts to save the companions in a
separate `stage2_reports_*` directory.

- `stage2_checkpoints.csv` records one row per checkpoint with state, nacelle
  angles, rotor thrust, wing loads, net forces, and checkpoint status.
- `stage2_rotors.csv` records one row per rotor per timestep with RPM, external
  flow, full hub quantities where available, induced inflow, mast-axis `T`,
  `H`, and `Y`, body forces, CG arm moments, and their source and status.
  Phase 1 axial thrust has its own column.
- `stage2_aero.csv` records one row per timestep with airflow, coefficient
  and wake coverage, wing-pylon and other airframe load diagnostics, and
  body-axis balance blockers.
- `stage2_blockers.csv` records the earliest blocker and the remaining limits by
  subsystem, with one row per applicable category at each evaluation. It
  also covers a blocked handoff before any timestep evaluation.

Units appear in column names where applicable. Empty numeric cells indicate
unavailable quantities, with status and reasons alongside. A blocked Phase 1
handoff produces a preflight-only row in the wide, checkpoint and aero
reports, along with the listed subsystem blockers. The rotor CSV has no
timestep rows when the preflight gate blocks evaluation.

## Primary-source review

The optional force demonstration can hold Phase 1 thrust and displays its
illustrative status in the console and CSV. The bundled strict and prescribed
paths leave operating Phase 2 loads blank where source-backed data are
unavailable. Flight validation requires independent measured XV-15 transition
data.

| Report and locator | Applicable data | Why no runtime values were imported |
| --- | --- | --- |
| [NASA TM-86833](https://ntrs.nasa.gov/citations/19860005773), Fig. 17, Tables 2–3 and Appendix A | Full-scale original metal-blade rotor on a hover test stand, tip Mach 0.60–0.73. Table 2 defines `COLL` at 0.75 radius in degrees, `RPM` in rev/min, `RHO` in kg/m³ and thrust in N. Fig. 17 uses thrust coefficient divided by solidity. | The report supplies paired stand data. TMPE accepts a pilot pitch input with no established mapping to the actuator-derived blade datum, and its design RPM and entered density are scenario inputs. A matched run and a separate installed-rotor applicability model are needed before applying the data to takeoff. |
| [NASA CR-177436](https://ntrs.nasa.gov/citations/19880016983), §7.1 and Figs. 7.1–7.3 (printed pp. 50–54) | Original XV-15 metal blades on an outdoor hover stand at nominal tip Mach 0.69. Figs. 7.1 and 7.2 compare `C_T` with wind-corrected power coefficient and figure of merit, respectively. Fig. 7.3 compares `C_T` with collective at 0.75 radius, with OARF runs at 582.8–586.2 RPM and WPAFB comparison points at several tip speeds. | The authors flag the OARF pitch readings and use them to show curve shape. The two facilities differ by about 4° in reported pitch. The comparison points are plotted, and TMPE lacks a mapping from pilot input to the test pitch datum. The stand curves cover hover. ATB curves elsewhere in the report describe a different blade system. |
| [NASA TM-81177](https://ntrs.nasa.gov/citations/19800015802), notation, Fig. 13, Table II and tunnel scale-data printout | Full-aircraft tunnel runs in helicopter, conversion and airplane configurations. Test configurations include changes to pylon and wing hardware. | TMPE has no ingested run map matching rotor-on/off configuration, flap/flaperon settings, tilt, airspeed, thrust and shaft power. Total tunnel loads require a consistent decomposition before use alongside separate rotor forces. |
| [NASA CR-176970](https://ntrs.nasa.gov/citations/19860020297), Chapter 2, Tables 1 and 5, and Chapter 5 | Configuration-specific hover download estimates combining out-of-ground-effect hover data and representative wing tunnel data. Table 5 gives download relative to total aircraft thrust at a selected power setting across flap settings. | These hover results do not define wake download across nacelle angle and forward speed. No fixed hover download fraction was applied to takeoff or conversion. |

TMPE leaves the CR-177436 hover estimate unavailable. The plotted axis
limits are display limits. A numerical pitch-to-thrust relationship would
need verified test points and applicable test conditions.

The existing fixed-CT demonstration uses the illustrative `CT=0.0102`
from `rotor.xml`, a 25 ft diameter and the XML design hover setting of
565 rev/min. At an entered density of 1.225 kg/m³, the diameter converts to
7.62 m, radius to 3.81 m, and angular speed to `565 × 2π/60` rad/s.
Evaluating `CT × ρ × πR² × (ΩR)²` gives 28,956.11 N per rotor and
57,912.21 N total. Output rounds each displayed value independently.

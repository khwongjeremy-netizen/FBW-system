# TMPE — XV-15 Vertical Flight Physics Prototype

Educational Python prototype that integrates an XV-15 takeoff, nacelle transition, and forward flight. It uses the repository’s geometry, wing-pylon tables, and rotor in-plane equations with labeled software-test assumptions.

## Usage

```bash
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py --mode custom
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py --mode experimental
```

From a terminal, the first command opens the menu with **Custom Flight Simulation** and **Custom Experimental Validation**. The flight editor prompts for basic inputs and offers advanced settings before the review. Enter keeps the displayed value, and typing `default` restores an individual setting. From the review, confirm, edit, restore all defaults, or cancel.

### Custom Experimental Validation

Choose menu item 2 to enter one operating condition or import a CSV. After TMPE saves the predictions, you can enter the reference measurements for one case, import a separate measurement CSV, or skip the comparison. Use `--validation-inputs` and `--validation-reference` to run a batch from the terminal. Use a Python environment with Matplotlib to render the PNGs.

```bash
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py \
  --mode experimental --non-interactive --validation-inputs conditions.csv \
  --validation-reference measurements.csv --output-dir output
```

The operating CSV requires a unique `test_id` for each row. Blank numeric fields record unknowns. Use `source` for a row-level citation and `<field>_source` to give an individual field its own citation. TMPE records the file and line for each imported row. These two illustrative operating rows exercise the single-rotor model.

```csv
test_id,model,rotor_rpm,thrust_coefficient,temperature_c,air_density_kg_m3,source
hover-low,isolated_hover,589,0.008,15,1.225,Illustrative operating conditions
hover-high,isolated_hover,589,0.012,15,1.225,Illustrative operating conditions
```

The measurement CSV uses `test_id,power_basis,calibrated_airspeed_kt,shaft_power_hp,source`. Match the operating `test_id` and use one row per measured shaft basis for that test. Valid bases are `single_rotor_shaft`, `left_rotor_shaft`, `right_rotor_shaft`, and `combined_rotor_shaft`. Use actual shaft measurements on the stated basis. Measured CAS is optional for shaft-power error and supplies the measurement's horizontal coordinate when available. Signed percentage error is `100 × (calculated − measured) / |measured|`. It is unavailable when either result is missing or the measurement is zero.

To compare against an existing saved prediction, pass its folder with `--validation-run`. Repeat the option for a batch. This refreshes the comparison artifacts in those folders and keeps the saved inputs and predictions.

```bash
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py \
  --validation-run output/tmpe_validation_EXAMPLE --validation-reference measurements.csv
```

Every test gets a unique directory with `inputs.json`, `prediction.json`, `blockers.json`, `comparison.json`, `percentage_errors.csv`, and `summary.txt`. When calculated states exist, `calculated_states.png` plots the available values from the steady operating point. `power_vs_airspeed.png` requires both calculated CAS and calculated shaft power. Experimental points use their own measured CAS and shaft horsepower, with separate symbols for each series and separate panels for each shaft basis. A multi-test run also saves a batch index, aggregate errors, and an aggregate graph when supported. JSON `null` and blank error cells represent unavailable values.

#### What the validation models calculate

- **Calibrated airspeed** uses independently supplied `true_airspeed_mps`, `temperature_c`, and `static_pressure_pa`. When static pressure is absent, TMPE can derive it from `air_density_kg_m3` and temperature using the dry-air ideal gas law. TMPE calculates subsonic pitot impact pressure and finds the equivalent speed at standard sea level. The result assumes ideal free-stream sensing. Real pitot installation and instrument corrections require independent calibration data. [NACA TR-837](https://ntrs.nasa.gov/citations/19930091914)
- **`isolated_hover`** computes shaft power for one uninstalled XV-15 metal-blade rotor in stationary hover. Supply `rotor_rpm`, `temperature_c`, `air_density_kg_m3` or `static_pressure_pa`, and exactly one of `thrust_coefficient` or `rotor_thrust_n`. True airspeed defaults to zero for this model. It uses the existing prescribed-thrust induced-inflow and profile-drag equations, scaled with density, disk area, and shaft tip speed. Installed wake, ground effect, and aircraft trim require other models. [NASA CR-166536, Appendix A](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=88)
- **`resolved_rotor`** computes provisional shaft power from independently resolved per-rotor states using the existing A-32 lift/inflow and profile power equations. Prefix the following fields with `left_` or `right_` as applicable. `shaft_omega_rad_s`, `effective_tip_speed_mps`, `q6_n`, `mu`, `total_inflow`, `induced_inflow`, `inflow_distribution`, `cs2`, `cc1`, `cc3`, `lateral_cyclic_rad`, `longitudinal_cyclic_rad`, `longitudinal_flap_rad`, `lateral_flap_rad`, `p_hat`, `q_hat`, and `profile_drag_factor`. Rates, angles, and aerodynamic coefficients follow the local wind-mast convention. Add `delta3_tan` for nonzero normalized rates and `coning_rad` for a nonzero `q_hat × mu` term. Both sides must calculate independently for combined shaft power. [A-32 equation](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=100) · [TMPE shaft-power audit](docs/TMPE_SHAFT_POWER_CHECKPOINT.md)
- **`aircraft_trim`** is the default assessment. It records available air data and operating configuration (`mass_kg`, `nacelle_deg`, `flap_deg`, `flaperon_deg`, `height_agl_m`, and `pitch_deg`). Installed-aircraft shaft power remains unavailable until TMPE has coupled thrust, induced-inflow and steady flap closure, control mixing and trim, the operating CG and geometry, and applicable wake, ground and airframe loads for the force and moment balance. A Figure A-12-style validation also requires matched flight-test conditions and the measured shaft basis for each point. [TMPE shaft-power audit](docs/TMPE_SHAFT_POWER_CHECKPOINT.md) · [NASA SP-2000-4517 Figure A-12](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=156)

See the equations, source documents, and model gaps in the [experimental validation physics audit](docs/TMPE_VALIDATION_PHYSICS_AUDIT.md).

#### Internal regression checks

Run `python3 -B -m unittest discover -s tests -v` for the regression suite. The fixed mathematical flight, NASA A-31 steady-trim check, and NASA isolated-hover power-coefficient check retain their internal entry points `--mode test --non-interactive --no-animate`, `--trim-benchmark`, and `--xv15-hover-regression`. The isolated-hover regression still accepts `--cp-tolerance-pct`.

### Custom settings

| Settings | Units and effect |
| --- | --- |
| `--wind-speed`, `--wind-from` | Speed in m/s. Meteorological bearing is clockwise from north and identifies the origin. 0° is north, 90° east, 180° south, and 270° west. The engine subtracts the wind travel vector from geographic ground velocity before rotating into body axes. |
| `--air-density`, `--temperature` | Density in kg/m³ feeds dynamic pressure and rotor loads. The default approximates standard sea-level conditions. Temperature in °C feeds the speed of sound and Mach calculations. |
| `--ground-elevation`, `--start-position N:E:AGL` | Position in metres from the runway origin. Aircraft altitude MSL is ground elevation MSL plus height AGL. Density stays at the selected constant value. The rotor ground-effect input uses hub height above the runway. |
| `--start-velocity N:E:UP`, `--start-attitude ROLL:PITCH:HEADING`, `--start-rates P:Q:R` | Ground velocity is in m/s. Roll is positive right wing down, pitch is positive nose up, and heading is clockwise from geographic north. Body rates are in degrees/s about the roll, pitch, and yaw axes. The illustrative controller targets the initial heading. |
| `--phase1-duration`, `--conversion-duration`, `--phase2-duration`, `--dt` | All in seconds. The timestep range is 0.01–0.1 s and the final step in each completed phase is shortened if necessary. |
| `--mass-kg`, `--rotor-rpm`, `--nacelle-start`, `--nacelle-end`, `--transition-flaps` | Mass in kg, common rotor speed in rpm, and common nacelle angles in degrees (0° forward and 90° up). Use `0:0`, `20:12.5`, `40:25`, or `75:47` degrees for the flap and flaperon pair. |
| `--rotor-model fixed-ct`, `--rotor-ct` | Illustrative fixed-CT baseline. The controller uses it with density, fixed RPM, and XML rotor geometry to establish reference thrust. |
| `--rotor-model collective`, `--collective-pitch`, `--collective-config` | Illustrative thrust baseline from a configured local pitch-to-CT relationship. Pitch is in degrees for both rotors. The bundled aircraft calibration is unavailable. An explicitly supplied model JSON can provide calibrated data or a labelled software-test fixture. |
| `--physics-mode strict`, `--pitch-mode nasa-trim`, `--aero-polar` | Strict reports available component loads and blockers. NASA trim pitch is optional and uses steady, level, chart-covered Phase 2 conditions. An optional external polar CSV uses `alpha_deg,cl,cd` for the geometric diagnostic and is recorded with the run. |

The illustrative mode integrates position, velocity, attitude, and body rates through all three phases while following the prescribed nacelle schedule. It stops if the model cannot continue, such as at descending runway contact or when takeoff fails. The strict audit cannot advance aircraft motion with the bundled load inputs. It samples the nacelle schedule while holding the initial state, then evaluates the Phase 2 starting condition and reports any unavailable loads. A blocked run saves its diagnostic records and returns exit status 1. Legacy vertical, planar, and prescribed-kinematic test interfaces remain available as Python functions.

A completed 0.98 s custom run with a west wind, an eastward initial heading, and a runway at 640 m MSL can be reproduced with this command.

```bash
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py \
  --mode custom --non-interactive --no-animate \
  --wind-speed 4 --wind-from 270 --air-density 1.18 --temperature 12 \
  --ground-elevation 640 --start-position 10:20:100 \
  --start-attitude 1:2:90 --start-velocity 0:24:1 \
  --phase1-duration .23 --conversion-duration .34 --phase2-duration .41 --dt .1
```

Playback defaults to Yes. Use `--no-animate` to skip opening it, `--animation-export PATH.html` or `--animation-export PATH.gif` for an explicit export, and `--plots history`, `--plots coefficients`, or `--plots all` for PNG reports. GIF export uses Matplotlib and Pillow. PNG plots use Matplotlib. Playback and plots use the recorded samples.

## Run records

Each run writes a unique `output/tmpe_run_<UTC timestamp>_<id>/` folder. Use `--output-dir` to change the parent directory or `--transition-audit PATH.csv` to save an additional copy of the audit. The terminal shows phase checkpoints and source notes. CSVs retain the evaluated samples with units in the column names and separate source and status fields.

| File | Contents |
| --- | --- |
| `run_inputs.csv` | Reviewed values, units, defaults, sources, applicable phases, validation status, and assumptions |
| `flight_audit.csv` | Complete per-timestep record |
| `phase_1_history.csv`, `transition_history.csv`, `phase_2_history.csv` | Phase state, loads, and coefficient histories |
| `aerodynamic_lookup.csv` | AoA, Mach, CL/CD table matches and fallbacks, wing lift and drag |
| `rotor_hy.csv` | Rotor forces, mast-axis H/Y, and operating inputs |
| `blockers_assumptions_status.csv` | Assumptions, source and status fields, and information on unavailable calculations |
| `stage2_aero.csv`, `stage2_rotors.csv`, `stage2_checkpoints.csv`, `stage2_blockers.csv` | Phase 2 aerodynamic, per-rotor, checkpoint and blocker records with scenario context |
| `stage2_strict_physics_mode.csv` | Full Phase 2 audit rows for a strict run |

Join timestep files by `run_id` and `sample_index`. Shared phase boundaries have an entry for each phase with the same integrated state. CSV generation runs independently of the animation choice.

## Architecture

```mermaid
flowchart TD
    A[Reviewed initial aircraft state] --> B[Helicopter takeoff]
    B --> C[Nacelle transition]
    C --> D[Forward flight]
    D --> E[Terminal checkpoints and CSV records]
    E --> F[Optional animation]
```

- Position, velocity, attitude, and body rates carry through both phase boundaries. The nacelles rotate during transition while the aircraft state advances.
- Rotor thrust follows the current rotor axes. During transition the model evaluates mast-axis H/Y from current rotor conditions and records the force directions.
- Wing lift and drag use current air-relative velocity and AoA. The lookup matches the reported Mach and flap settings and interpolates within covered AoA and mast angles. Fallback values are labeled in the audit.

## Data and model limits

- `mass.xml`, `rotor.xml`, and `geometry.xml` supply the design mass, rotor geometry, and cited configuration values.
- Assumed test controls blend axial thrust based on the prototype CT of 0.0102 at fixed 565 RPM, with 5 m/s climb and 55 m/s forward-speed targets. The attitude controller uses interpolated diagonal inertia. Complete tail and fuselage loads, rotor hub couples, and vibration are outside the load model.
- Illustrative wing coefficients may use the nearest supported Mach boundary at the same AoA or a flat-plate estimate. The audit records assumed rotor and wing-wake inputs. The strict NASA calculation requires the sourced rotor correction and table coverage before it can evaluate the corresponding loads.
- This prototype and its default inputs are for software and equation testing. XV-15 flight-test validation is pending.

## References and maintenance

- [Source registry](MY_physics_engine/data%28v.2%29/sources.xml) preserves original citations.
- [NASA TM-81244](https://ntrs.nasa.gov/api/citations/19810001546/downloads/19810001546.pdf), printed p. 4 / PDF p. 6: checked 0° airplane / 90° helicopter nacelle convention; printed p. 2 / PDF p. 4: 13,000 lb design gross weight. Registered as S14.
- The supplied geometry claims retain their verification flags. [NotebookLM geometry response](MY_physics_engine/data%28v.2%29/notebooklm_geometry_recovery_2026-11-10.md)
- [Debugging guide](docs/TMPE_DEBUGGING.md) and [physics/variable reference](docs/TMPE_REFERENCE.md).
- The quick and detailed word banks remain in the Python script.

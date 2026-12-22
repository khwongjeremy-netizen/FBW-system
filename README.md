# TMPE — XV-15 Vertical Flight Physics Prototype

Educational Python prototype that integrates an XV-15 takeoff, nacelle transition, and forward flight. It uses the repository’s geometry, wing-pylon tables, and rotor in-plane equations with labeled software-test assumptions.

## Usage

```bash
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py --mode custom
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py --mode test --non-interactive --no-animate
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py --mode benchmark
python3 -B -m unittest discover -s tests -v
```

From a terminal, the first command opens the mode menu. The custom editor prompts for basic inputs and offers advanced settings before the review. Enter keeps the displayed value, and typing `default` restores an individual setting. From the review, confirm, edit, restore all defaults, or cancel.

The fixed mathematical test starts stationary and level on the runway at 1.225 kg/m³ and 15 °C with calm wind, 5,896.70081 kg mass, 565 RPM, prototype CT 0.0102, and 40° flap / 25° flaperon. Phase 1 runs for 10 s, conversion ramps the nacelles from 90° to 0° over 12 s, and Phase 2 runs for 20 s. The total is 42 s. `--trim-benchmark` is the original entry point for the isolated NASA steady-trim comparison. `--check-nasa-wing-lookup` checks an exact CL/CD table point.

Run the separate preliminary Figure A-12 flight-test preflight with `python3 MY_physics_engine/xv15_flight_test_benchmark.py`. It saves a CSV, a PNG (requires Matplotlib), and a report under `output/`. Exit status 1 indicates that the engine could not establish the conditions needed to evaluate flight-test shaft power. Use `--output-dir` to select a different parent directory.

### External experimental validation

```bash
python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py --mode experimental
```

Use a Python environment with Matplotlib for the PNG. The mode is also available as menu item 5 or `--experimental-validation`. Each run writes `points.csv`, `power_coefficient_comparison.png`, and `summary.txt` to a unique folder under `output/`. Set `--output-dir` to choose the parent folder.

TMPE compares its predicted power coefficient with the wind-corrected measurements for the full-scale XV-15 metal-blade rotor at NASA Ames. It takes the prescribed thrust coefficient and tip Mach from the original test report, matched by run and point. The engine solves induced inflow and calculates induced and profile power in coefficient space. The measured power coefficient enters the scoring calculation only. [NASA CR-2017-219486, Table A-2](https://ntrs.nasa.gov/api/citations/20180000109/downloads/20180000109.pdf#page=74) · [NASA TM-86833, Appendix A](https://ntrs.nasa.gov/api/citations/19860005773/downloads/19860005773.pdf#page=11) · [NASA CR-166536, Appendix A](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=88)

The comparison evaluates power at a supplied thrust in isolated, axisymmetric hover. A control-driven replay would require calibrated blade pitch, cyclic control and flap states. Installed rotor effects, ground effect, forward flight, climb and transition fall outside this mode. The CSV retains unsupported points and flags missing or inconsistent operating records with blank predictions and a reason.

The default pass threshold is 15% absolute relative error in power coefficient at each evaluated point. Change it with `--cp-tolerance-pct`. The run exits with status 0 when it produces the artifacts, evaluates every supported point and meets the threshold. It exits with status 1 for a failed assertion or report error. Physically unsupported points are counted separately.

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

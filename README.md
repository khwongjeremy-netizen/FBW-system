# TMPE — XV-15 Vertical Flight Physics Prototype

Educational Python prototype that integrates an XV-15 takeoff, nacelle transition, and forward flight. It uses the repository’s geometry, wing-pylon tables, and rotor in-plane equations with labeled software-test assumptions.

## Usage

```bash
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py'
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' --non-interactive --no-animate --wind-speed 4 --wind-from 270
python3 -m unittest discover -s tests -v
```

TMPE shows the scenario before calculating. Accept the reviewed values with Enter at **Edit run inputs? [y/N]**, or answer Yes to edit them individually. Enter at any input prompt keeps its current value. The default flight starts stationary and level on the runway with calm air at 1.225 kg/m³ and 15 °C, 5,896.70081 kg mass, 565 RPM, baseline CT 0.0102, and 40° flap / 25° flaperon. Phase 1 lasts 10 seconds, transition ramps both nacelles from 90° to 0° over 12 seconds, and Phase 2 lasts 20 seconds. The total is 42 seconds.

- **Animation.** The **Show the animation after the simulation? [Y/n]** prompt defaults to Yes. `--animate` and `--no-animate` set the choice directly. `--non-interactive` accepts the reviewed inputs and uses the animation default unless an animation flag is given. TMPE saves the reports before opening the animation or saving `tmpe-flight.html` in the run folder on a headless system. The interactive player starts at 0.5× and offers speeds from 0.25× to 4×. Use `--animation-export PATH.html` or `--animation-export PATH.gif` for an explicit export. GIF export uses Matplotlib and Pillow.
- **Weather and timing.** Use `--air-density` (kg/m³), `--temperature` (°C), `--wind-speed` (m/s), `--wind-from` (degrees clockwise from north), `--phase1-duration`, `--conversion-duration`, `--phase2-duration`, or `--dt` (seconds).
- **Initial state and aircraft.** Use `--start-position N:E:AGL` (m), `--start-velocity N:E:UP` (m/s), `--start-attitude ROLL:PITCH:HEADING` (degrees), `--start-rates P:Q:R` (degrees/s), `--mass-kg`, `--rotor-rpm`, `--rotor-ct`, `--nacelle-start`, `--nacelle-end`, or `--transition-flaps FLAP:FLAPERON` (degrees). Flap pairs are `0:0`, `20:12.5`, `40:25`, and `75:47`.
- Use `--check-nasa-wing-lookup` to check an exact CL/CD point or `--trim-benchmark` to run the isolated GTRS trim comparison.

## Run records

Each run writes a unique `output/tmpe_run_<UTC timestamp>_<id>/` folder. Use `--output-dir` to change the parent directory or `--transition-audit PATH.csv` to save an additional copy of the audit. The terminal shows phase checkpoints and source notes. CSVs retain the evaluated samples with units in the column names and separate source and status fields.

| File | Contents |
| --- | --- |
| `run_inputs.csv` | Reviewed inputs, units, sources, and assumptions |
| `flight_audit.csv` | Complete per-timestep record |
| `phase_1_history.csv`, `transition_history.csv`, `phase_2_history.csv` | Phase state, loads, and coefficient histories |
| `aerodynamic_lookup.csv` | AoA, Mach, CL/CD table matches and fallbacks, wing lift and drag |
| `rotor_hy.csv` | Rotor forces, mast-axis H/Y, and operating inputs |
| `blockers_assumptions_status.csv` | Assumptions, source and status fields, and information on unavailable calculations |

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
- Uncovered wing coefficients use the nearest supported Mach boundary at the same AoA or a flat-plate estimate. The audit records assumed rotor and wing-wake inputs.
- This prototype is for software and equation testing. XV-15 flight-test validation is pending.

## References and maintenance

- [Source registry](MY_physics_engine/data%28v.2%29/sources.xml) preserves original citations.
- [NASA TM-81244](https://ntrs.nasa.gov/api/citations/19810001546/downloads/19810001546.pdf), printed p. 4 / PDF p. 6: checked 0° airplane / 90° helicopter nacelle convention; printed p. 2 / PDF p. 4: 13,000 lb design gross weight. Registered as S14.
- The supplied geometry claims retain their verification flags. [NotebookLM geometry response](MY_physics_engine/data%28v.2%29/notebooklm_geometry_recovery_2026-11-10.md)
- [Debugging guide](docs/TMPE_DEBUGGING.md) and [physics/variable reference](docs/TMPE_REFERENCE.md).
- The quick and detailed word banks remain in the Python script.

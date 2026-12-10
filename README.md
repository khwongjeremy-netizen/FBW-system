# TMPE — XV-15 Vertical Flight Physics Prototype

Educational Python prototype that integrates an XV-15 takeoff, nacelle transition, and forward flight. It uses the repository’s geometry, wing-pylon tables, and rotor in-plane equations with labeled software-test assumptions.

## Usage

```bash
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py'
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' --wind-speed 4 --wind-from 270
python3 -m unittest discover -s tests -v
```

- The default run takes no inputs. Phase 1 lasts 10 seconds, transition lasts 12 seconds, and Phase 2 lasts 20 seconds for 42 seconds total. Defaults are calm air at 1.225 kg/m³ and 15 °C, with 40° flap and 25° flaperon.
- To vary conditions, use `--air-density` (kg/m³), `--temperature` (°C), `--wind-speed` (m/s), `--wind-from` (degrees), `--dt` (seconds), or `--transition-flaps FLAP:FLAPERON` (degrees).
- The simulation and CSV audit use the Python 3 standard library. Use `--transition-audit PATH.csv` to choose where the per-step audit is written.
- The animation opens automatically after a completed run with an interactive Matplotlib backend. Without a graphical display, TMPE saves `output/tmpe-flight.gif` with Matplotlib and Pillow or `output/tmpe-flight.html` if those libraries are unavailable. Use `--animation-export PATH.gif` to choose a GIF destination.
- Use `--check-nasa-wing-lookup` to check an exact CL/CD point or `--trim-benchmark` to run the isolated GTRS trim comparison.

## Architecture

```mermaid
flowchart TD
    A[Initial aircraft state] --> B[10 s helicopter takeoff]
    B --> C[12 s nacelle transition]
    C --> D[20 s forward flight]
    D --> E[Recorded states, audit, and animation]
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

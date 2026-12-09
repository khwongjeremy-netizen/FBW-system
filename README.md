# TMPE — XV-15 Vertical Flight Physics Prototype

Educational Python project exploring XV-15 vertical takeoff and nacelle transition.

- **Built:** Cited XML aircraft data, vertical force balance, ground support and time integration with supplied forces.
- **In progress:** Aircraft-specific rotor thrust modeling; takeoff simulation remains blocked by missing data and operating inputs.
- **Scope:** Vertical takeoff mechanics, a prescribed nacelle conversion, Phase 2 diagnostics for three body forces and three CG moments, and optional prescribed or illustrative motion.
- **Validation:** Tests check software and equations; no validated XV-15 trajectory is claimed.
- **Long-term goal:** Explore flight dynamics and control.
## Usage

```bash
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py'
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' --diagnostics
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' --verbose
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' --duration 5 --conversion-duration 12 --transition-duration 10 --dt 0.1
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' --animate
python3 'MY_physics_engine/tiltrotor_modeling_physics_engine(TMPE).py' --animation-export output/tmpe-flight.gif
python3 -m unittest discover -s tests -v
```

- The terminal run and CSV reports use the Python 3 standard library.
- Optional plots require Matplotlib (`python3 -m pip install matplotlib`). Add `--plot coefficients` for the NASA wing-pylon curves and runtime lookup markers, `--plot history` for height, ground speeds, nacelle angles, wing lift and drag, and net vertical force, or `--plot` for both. TMPE saves the PNGs in `output/` by default. Use `--plot-dir PATH` to choose another directory. Unavailable run values appear as gaps.
- The optional animation opens after the reports with `--animate` and an interactive Matplotlib backend. Use Play, Reset, the phase timeline, and Playback speed to review recorded states. `--animation-export PATH.gif` writes a GIF with Matplotlib and Pillow and works without a display.
- The educational duration defaults are 10 seconds for Phase 1, 12 seconds for conversion, and 10 seconds for Phase 2. Override them with `--duration`, `--conversion-duration`, or `--transition-duration`. A zero duration shows a single state for that phase, with the target nacelle angles applied immediately for zero-duration conversion.
- During the prescribed conversion, TMPE holds the Phase 1 ending position and velocity and calculates only the nacelle angles. Normal output shows conversion completion and angle checkpoints even if Phase 2 is blocked. The Phase 2 audit CSV retains every evaluated flight timestep and records the conversion summary.
- Diagnostics shows XML loading records and force-model blockers. Verbose adds equations and the secondary freestream AoA trace. Flags can be combined.
- Without a Phase 2 mode flag, answer Yes for strict physics or No for the illustrative force demonstration. The demonstration can inherit an airborne Phase 1 software fixture, with its assumptions labeled in the terminal and audit CSV.
- NASA wing-pylon lookup is the default in every Phase 2 motion mode. Use `--transition-aero nasa` to select it explicitly, `--transition-polar FILE` for a user CSV, or `--transition-aero constants` for the illustrative CL/CD pair. The terminal and audit list the outcome and sources for each evaluated query. [NASA lookup demonstration](docs/TMPE_TRANSITION.md#nasa-cr-166536-wing-pylon-coefficients)
- Use `--phase2-hy-mode a31-reference` to display the fixed NASA benchmark. Use `--phase2-hy-mode illustrative` to exercise the H/Y calculation with labeled software-test defaults. Equation mode accepts `--phase2-hy-inputs FILE` for missing inputs at a matched condition. [H/Y commands and input fields](docs/TMPE_TRANSITION.md#nasa-rotor-in-plane-forces)
- `--transition-strict` evaluates available rotor and airframe loads and stops when the required loads are incomplete. Supply an independent starting height and velocity with `--transition-start-height-m` and `--transition-start-velocity FORWARD:RIGHT:UP`. The Phase 1 thrust fixtures cannot supply a strict airborne state. [Phase 2 commands](docs/TMPE_TRANSITION.md)
- `--transition-kinematic FORWARD:[RIGHT:]UP` prescribes constant ground-relative velocities in m/s for post-conversion flight, with nacelles held at the targets. A supplied pitch enables the per-rotor external-flow calculation, and forces remain diagnostic. `--transition-force-demo` selects the illustrative forward/up integrator. `--trim-benchmark` runs the isolated GTRS trim comparison. [Phase 2 evidence and assumptions](docs/PHASE2_DATA_AND_ASSUMPTIONS.md)

## Architecture

```mermaid
flowchart TD
    A[Aircraft: XML values and citations] --> B[Helicopter configuration and selected mass]
    B --> C[Separate left and right rotor model readiness]
    C --> D{Both thrusts and other loads known?}
    D -->|No| E[Unavailable: report missing inputs; preserve state]
    D -->|Yes| F[Project thrust; subtract weight]
    F --> G[Ground support and vertical integration]
    G --> H[Update height and upward velocity]
    H --> C
```

- `calculate_proprotor()` evaluates each rotor's input readiness; no supported actual rotor law exists yet.
- `rotor_force_body_n()` projects axis thrust: `(T cos(beta), 0, -T sin(beta))`; body axes are forward/right/down.
- `vertical_force_balance()` uses upward-positive forces: `F = TL sin(betaL) + TR sin(betaR) + Fother - mg`.
- `integrate_vertical()` holds force constant over each step: `h += v*dt + 0.5*a*dt²`, `v += a*dt`. Ground support prevents downward acceleration at rest on the runway; ground crossings stop at zero height.
- `simulate_takeoff()` reevaluates forces each step. Its optional Python `force_provider(time, height, upward_velocity)` supplies left/right thrust and other upward force in SI. This extension supports mechanics tests and future source-backed models; test forces are not XV-15 performance data.
- Wing AoA helpers and word banks remain available. Wing freestream lift does not determine takeoff.

## Data and model limits

- `mass.xml`: selected design gross weight, interpreted as aviation gross weight in lb; standard-gravity conversion to mass and weight is explicit.
- `rotor.xml`: diameter, per-rotor disk area and design hover RPM. Design RPM is not a commanded rotor setting.
- `engine.xml`: per-engine takeoff rating, tied to its stated standard-day condition and duration; not actual mast power.
- `aircraft.xml`: engine count and cited helicopter nacelle orientation.
- `geometry.xml`: existing geometry and NotebookLM recovery with per-item citations, units and verification flags.
- `relationships.xml`: reported 93% transmission relationship retained for inspection; no unverified operating power or equal power split is inferred.
- The reported 7% OGE hover download is not applied to ground liftoff. Ground effect, wake download and climb/drag loads need applicable models.
- Ideal hover momentum theory alone cannot establish actual mast power, losses, collective or a thrust law valid through ground liftoff and climb. No ideal estimate is substituted for actual thrust.
- `LOADED` means parsing succeeded; it does not certify aircraft data. Unknown values remain `None`.
- Phase 2 reports body forward/right/down force and CG roll/pitch/yaw moment availability, with per-rotor external flow where attitude and operating inputs are known. The prescribed flight and optional planar force demonstration use fixed heading. [Transition equations and CSVs](docs/TMPE_TRANSITION.md)
- Tests verify equations and software behavior, not agreement with XV-15 flight-test thrust or trajectories.

## References and maintenance

- [Source registry](MY_physics_engine/data%28v.2%29/sources.xml) preserves original citations.
- [NASA TM-81244](https://ntrs.nasa.gov/api/citations/19810001546/downloads/19810001546.pdf), printed p. 4 / PDF p. 6: checked 0° airplane / 90° helicopter nacelle convention; printed p. 2 / PDF p. 4: 13,000 lb design gross weight. Registered as S14.
- The supplied geometry claims retain their verification flags. [NotebookLM geometry response](MY_physics_engine/data%28v.2%29/notebooklm_geometry_recovery_2026-11-10.md)
- [Debugging guide](docs/TMPE_DEBUGGING.md) and [physics/variable reference](docs/TMPE_REFERENCE.md).
- The quick and detailed word banks remain in the Python script.

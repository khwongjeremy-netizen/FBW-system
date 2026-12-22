# TMPE shaft-power investigation checkpoint

**2026-12-21 · Repository baseline `77c52e2`**

The smallest useful addition is a per-rotor steady-flight evaluation of CR-166536 Appendix A, rotor subsystem §11. It would calculate the power required by the rotor from its aerodynamic operating state, then obtain shaft torque from power and shaft speed. TMPE already calculates the power scale's inputs and several upstream aerodynamic quantities. A source-confirmed power equation, a matched rotor operating state, and an A-31 comparison with power and torque held out remain the immediate requirements.

The recovered conversation contains the completed benchmark audit and the subsequent interrupted calculation. The checkout was clean at `77c52e2`. The earlier A-31 fixture, coefficient replays, blade and inflow code, and documentation were already committed. The interrupted investigation supplied eight aerodynamic blade segments in memory and ran conditional checks with printed thrust. It left no pending code changes. The numbers below preserve those checks. This checkpoint is the only repository addition for this investigation. [Existing A-31 audit and model assumptions](PHASE2_DATA_AND_ASSUMPTIONS.md#tr-1195-1-benchmark-and-evaluation-limits)

## 1. Equations required

### Power scale and mechanical conversion

Evaluate the right and left rotors separately with their local wind-mast variables. Below, rotor subscripts are omitted, $\Omega$ is mechanical shaft speed, and $\Omega'$ is the effective speed used for aerodynamic normalization. $\rho$ is density, $R$ is radius, $n_b$ is blade count, $c_b$ is reference chord, and $a_{\mathrm{eff}}$ is NASA's operating lift-curve slope $a_R$ or $a_L$.

$$
\begin{aligned}
\Omega&=2\pi\,\mathrm{RPM}/60, & V_{\mathrm{tip,eff}}&=\Omega' R,\\
A&=\pi R^2, & \sigma&=\frac{n_b c_b}{\pi R},\\
DN&=\rho A V_{\mathrm{tip,eff}}^2, &
Q_6&=\tfrac12\sigma a_{\mathrm{eff}}DN.
\end{aligned}
$$

$DN$ and $Q_6$ are forces. A-20 defines $DNQ=DN\,V_{\mathrm{tip,eff}}/550$ when force is in lbf and speed is in ft/s. The equivalent SI prefactor for §11 is $Q_6V_{\mathrm{tip,eff}}$ in watts. Write the two dimensionless §11 terms as $F_{\mathrm{lift}}$ and $F_{\mathrm{profile}}$. A candidate implementation can evaluate power and torque without either printed result as an input.

$$
P_{\mathrm{shaft}}=Q_6V_{\mathrm{tip,eff}}(F_{\mathrm{lift}}+F_{\mathrm{profile}}),\qquad
Q_{\mathrm{shaft}}=\frac{P_{\mathrm{shaft}}}{\Omega},\qquad
\mathrm{SHP}=\frac{P_{\mathrm{shaft}}}{745.69987158227}.
$$

Use N·m for $Q_{\mathrm{shaft}}$ and W for $P_{\mathrm{shaft}}$. The customary-unit check is $Q_{\mathrm{ft\cdot lbf}}=550\,\mathrm{SHP}/\Omega$. NASA's $Q_R,Q_L$ are positive for torque resisting each rotor's rotation. At steady RPM the drive supplies the balancing torque. The two power requirements add when both are available. [CR-166536 pp. A-12–A-13, A-15–A-21 and A-32](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=100) · [Existing mechanical horsepower constant](../MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py#L898)

### Section 11 expression to verify against the scan

The indexed A-32 page identifies the lift/inflow/flapping term and the profile-drag term. Its braces around the flapping and cyclic terms are incomplete. The following is an algebraic candidate for checking against the page, with the rate-adjusted flap combinations written as $x=\bar a_1-\hat p$ and $y=\bar b_1-\tfrac43 K\lambda_i+\hat q$. The barred angles and normalized rates are in the local **wind-mast** frame. $a_{\mathrm{cone}}$ is NASA's operating $a_{0R}$ or $a_{0L}$.

$$
\begin{aligned}
F_{\mathrm{lift}}={}&C_{S2}(\lambda-\tfrac12\mu\hat p)
  -C_{C1}(\lambda^2-\mu\lambda\bar a_1)
  -\tfrac12 C_{C3}(x^2+y^2)\\
 &-\bar B_1\!\left[(\tfrac12 C_{C3}+C_{S2}\lambda)x
                    +\tfrac12 C_{C1}\lambda\mu\right]
  +\bar A_1(\tfrac12 C_{C3}+C_{S2}\lambda)y\\
 &-\tfrac12 C_{C3}\tan\delta_3\,(\bar b_1\hat p+\bar a_1\hat q),\\[3pt]
F_{\mathrm{profile}}={}&C_{df}\sqrt{1+\tfrac{16}{9}\lambda^2}
                 \left(\tfrac34+\tfrac23\mu^2-a_{\mathrm{cone}}\mu\hat q\right).
\end{aligned}
$$

For A-31, the fixture has zero body rates, so $\hat p=\hat q=0$, $\Omega'=\Omega$, and the explicit rate terms vanish. The lift term still needs the steady flap angles, cyclic, and the $K\lambda_i$ term. The explicit profile coning term vanishes at this trim point. The indexed torque denominator appears as $\Omega^2$. That would have units of angular momentum after dividing power by it. The mechanical equation above uses one power of the shaft speed and agrees with the existing A-31 unit check. Confirm the actual printed glyph independently of the dimensional check. [CR-166536 §11, printed A-32](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=100)

### Upstream equations

- **Local flow and controls.** A-16–A-21 transform velocity and rates to each rotor's mast and wind-mast axes. $\mu=\operatorname{hypot}(U_{HM},V_{HM})/(\Omega'R)$, $\lambda_0=-W_{HM}/(\Omega'R)$, $\lambda=\lambda_0+\lambda_i$, and $w_i=\lambda_i\Omega'R$. Rotate the mast swashplate harmonics $(A_1,B_1)$ and any supplied mast flaps $(a_1,b_1)$ to the wind-mast convention using their respective transforms and the signed azimuth $\xi$. [CR-166536 pp. A-16–A-21 and A-28](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=89)
- **Blade aerodynamics.** With $u_n=TW1_n-TW3_n$ and $v_n=TW2_n+TW4_n$ from the A-14–A-15 twist integrals, A-21 gives $C_{Sn}=u_n\sin\theta_0+v_n\cos\theta_0$ and $C_{Cn}=u_n\cos\theta_0-v_n\sin\theta_0$. §11 uses $C_{S2},C_{C1},C_{C3}$. A-20–A-22 also supply the effective $a_{\mathrm{eff}}$, $C_T=T/DN$, $\alpha_r=7C_T/(\sigma a_{\mathrm{eff}})$, drag $C_d$ with the Mach-rise correction and cap, and $C_{df}=C_d/(n_ba_{\mathrm{eff}})$. In the candidate profile scaling, $Q_6 C_{df}=\sigma DN C_d/(2n_b)$. The advancing tip Mach enters the blade calculation. The power scale itself uses $\Omega'R$. [CR-166536 pp. A-14–A-22](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=88)
- **Inflow and flapping closure.** Fig. A1-3 evaluates $\lambda_i$ for a given $T$ using the tip-loss, ground/washout, and inter-rotor factors. A-29 gives $K$ from $\mu$, fuselage sideslip, and the deck constants. For an independently predicted $T$, A-25 supplies an outer thrust update $T_2$ and thrust-limit logic. The steady flap solve reduces to $\mathbf A(\bar a_1,\bar b_1)^\mathsf{T}=\mathbf B$. It needs the full forcing vector and the operating coning input from A-22. Use the matching sign and limit conventions when iterating thrust, inflow and flap together. [CR-166536 Fig. A1-3 and pp. A-25–A-29](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=92)

## 2. Variables already available in TMPE

| Required quantity | TMPE availability |
| --- | --- |
| $\rho$, temperature, rotor geometry, $\sigma$, $\tan\delta_3$, RPM | Environment and XML provide the base inputs. The nominal GTRS blade deck uses the 25-ft rotor, three blades, and a 14-in reference chord. A-31 supplies 589 rpm independently of the 565-rpm design-hover default. |
| $\Omega,\Omega'$, $\Omega'R$, $DN,\mu,\lambda_0,\xi,\hat p,\hat q$, tip Mach | The rotor-flow evaluator computes them per side when it has matched velocity, attitude, and required rate/geometry inputs. RPM and density also suffice for the force scale in the zero-rate case. |
| $a_{\mathrm{eff}},Q_6,C_T,\alpha_r,C_d,C_{df}$ | The blade evaluator has the lift and drag equations. The $C_T,\alpha_r,C_d,C_{df}$ chain needs a supplied or independently calculated axial $T$. The Phase 1 fixed and illustrative thrust laws describe separate models. |
| $C_{S2},C_{C1},C_{C3}$, $\bar A_1,\bar B_1$ | TMPE already integrates $TW$ through order 3 and emits `in_plane_derived_cc3` when the deck and root collective are supplied. Current H/Y inputs select $C_{C1},C_{C2}$, so a power evaluator needs the existing derived $C_{C3}$ explicitly. Cyclic rotation is implemented. The bundled geometry lists stations but leaves the active aerodynamic segment count unset. |
| $K,\lambda_i,\lambda,a_{\mathrm{cone}},\bar a_1,\bar b_1$ | $K$, the inner inflow iteration for supplied thrust, coning, and the flap transforms exist. The existing flap path can accept explicit operating flap angles or advance them with supplied matrices, forcing and prior state. The A-26 stiffness matrix is already derived conditionally. |
| Rotor shaft torque and power | The benchmark compares printed shaft power, its $C_P$ normalization, and torque obtained by dividing that same power by shaft speed. The hover diagnostics contain conditional rating and induced-power calculations. Operating §11 power and torque have no independent evaluator. |

[Operating-point types and rotor-flow evaluator](../MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py#L1343) · [Blade and pitch constants](../MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py#L1913) · [Twist integration](../MY_physics_engine/xv15_hy_blade.py#L79) · [Inflow corrections and iteration](../MY_physics_engine/xv15_hy_inflow.py#L74) · [Current A-31 power and torque comparison](../MY_physics_engine/xv15_trim_benchmark.py#L209)

## 3. Missing variables and equations

| For a calculation at a supplied operating point | For a prediction from flight condition and controls |
| --- | --- |
| Verify and implement §11's lift and profile terms and the SI conversion. Feed both rotors' resolved, source-tagged states. | Add the A-25 outer $T_2$ update, its convergence and load-limit rules, and the applicable $C_T/\sigma$ surface. $C_T=T/DN$ alone only normalizes an already known force. |
| Require matched operating $T$ or a complete aerodynamic state that already provides drag and inflow. Require local flaps and cyclic plus the blade deck. Reuse the existing inner inflow solution where the corrections are available. | Complete the A-27–A-28 steady forcing vector, including cyclic contributions, and solve for the local flap angles. Iterate the coupled thrust, inflow and flap state. Acquire matched operating swashplate controls or a trim solution for each new condition. |

The A-30 $C_{1R/L}$ blocker for $H$, the full mast H/Y force calculation, and the hub-to-CG moment sums are separate from the §11 dependency list. A-31's zero rates also remove the need for rate-dependent hub-arm corrections in this initial benchmark. The full steady-flap solve can use $\mathbf A\mathbf x=\mathbf B$ directly, so the dynamic $\mathbf C$ matrix, prior flap state, and timestep can stay outside this module. [CR-166536 pp. A-25–A-32](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=93) · [TMPE flap matrix and state handling](../MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py#L2404)

## 4. Sources and assumptions requiring confirmation

1. **A-32 equation.** The public NASA page is indexed, while the page image was inaccessible during this investigation. Read the scan or matching GTRSIM implementation to settle the $C_{C3}$ bracket boundaries, cyclic signs, pitch-flap term, and printed speed denominator. Check the profile multiplier and subscript placement at the same time. The Bell predecessor is a source for tracing equation history. Its aircraft data belong to its own model. [CR-166536 A-32](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=100) · [CR-166535 GTRSIM guide](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166535_881.pdf) · [NASA CR-114614](https://ntrs.nasa.gov/citations/19730022217)
2. **Blade cutout and pitch datum.** CR-166535 Appendix I p. I-3 lists `XNASEG = 8`. From the tip-first station list that ends at $r/R=0.1333$. The interrupted check used this value locally. Verify the deck revision matches CR-166537 A-31 and confirm the root collective and zero-lift conventions. Keep the printed 42.6151° swashplate collective with its existing provenance. The separately printed 1.717° governor term is already accounted for in the A-131 collective definition. [GTRSIM deck, p. I-3](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166535_881.pdf#page=169) · [CR-166536 pp. A-14–A-15 and A-131–A-132](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf) · [TMPE blade data](<../MY_physics_engine/data(v.2)/xv15_hy_blade.csv>)
3. **Coning, rates, and frame.** With reported thrust, the literal $K_{\rm HUB}$ unit gives about 2.48454° versus the printed 2.2096°. Treating the printed spring number as ft·lbf/rad reproduces the latter as an inference. Preserve the current unit until the code or source resolves it. Confirm the A-31 $a_1,b_1$ column is in mast axes before rotation. Verify the printed priming conventions for advancing Mach and coning before using nonzero body rates. Zero rates hide this distinction and make the explicit coning term in the A-32 profile expression vanish. Coning still affects a computed flap solution. [CR-166536 pp. A-21–A-22, A-28 and B-16–B-17](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf) · [A-31 source](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166537_883.pdf#page=121)
4. **Reference case and measurement station.** Use the existing A-31 scan transcription for density, outside temperature, RPM, air-relative body velocity and controls. The indexed A-31 text misaligns several rows. Use the two rotor shaft results separately. Engine-side SHP, transmission losses, drive limits, fuel use, and the flight-test power sweep in Figure A-12 are outside the steady-rotor checkpoint. [A-31 reference CSV](<../MY_physics_engine/data(v.2)/xv15_hy_trim_benchmark.csv>) · [NASA SP-2000-4517 Figure A-12](https://www.nasa.gov/wp-content/uploads/2023/04/sp-4517.pdf#page=156)

The GTRSIM guide provides a separate check on the coning convention. Figure 5-1 prints 7,328 lbf, 589 rpm, and 0.05396 rad coning for its hover example. Substituting those inputs and the Appendix I blade deck into A-22 gives 0.05395885 rad with 180,000 ft·lbf/rad and 0.04418308 rad with the literal per-degree conversion. The same example gives 9,040 ft·lbf and about 1,014 hp, consistent with the first power of the angular speed. These checks support the inferred spring convention and the mechanical power equation independently of the A-31 fit. Keep the hover case separate from the A-31 input set. [CR-166535 Figure 5-1, printed pp. 51–52](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166535_881.pdf#page=61) · [Appendix I rotor deck](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166535_881.pdf#page=169)

## 5. Minimal implementation plan

1. Confirm the A-32 algebra in §4. Hand-check the zero-rate specialization and independently evaluate the normalizations in both unit systems before adding an evaluator.
2. Add one pure per-rotor evaluator for an already resolved, steady, powered operating point. Pass the existing aerodynamic outputs, signed angles and rates, and shaft speed. Return separate lift and profile powers, total W/SHP and N·m, and source/status information. Guard positive finite shaft speed and normalization, and preserve unavailable results for missing required quantities. Keep input provenance for replayed thrust, inflow, and flap angles.
3. Call it from the existing A-31 benchmark as a separately labeled conditional comparison. Keep the existing $P/\Omega$ replay so the mechanical identity and the aerodynamic comparison each have a visible result. Use physical shaft normalization $C_P=P/[\rho A(\Omega R)^3]$ and $C_Q=Q/[\rho A R(\Omega R)^2]$ if coefficients are added. Label each denominator because §11's force and power scales use $\Omega'$. The two shaft-normalized coefficients are equal numerically for consistent units.
4. Once the conditional benchmark is understood, add only the steady A-25/A-27–A-29 closure if the next objective is a thrust-and-power prediction from operating conditions. Keep the first module scoped to the rotor operating point and the benchmark path.

## 6. Verification with the existing A-31 benchmark

**Reference targets per rotor.** The case is the CR-166537 GTRS 80.00-kt true / 80.01-kt calibrated trim at 15° mast angle and 589 rpm. The printed outputs are 540.4 hp, 4,819 ft·lbf, and $C_P=0.000556$. At $\Omega=61.67994$ rad/s, 540.4 hp is 402.976 kW and implies 4,818.747 ft·lbf. The tabulated torque implies 540.428 hp. This establishes the unit conversion within the printed rounding. It leaves the aerodynamic power equation to be checked separately. [CR-166537 A-31](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166537_883.pdf#page=121) · [Existing benchmark code](../MY_physics_engine/xv15_trim_benchmark.py#L216)

| Verification level | Inputs and comparisons |
| --- | --- |
| Mechanical identity and isolated terms | Use the identity above for a units-only check. Test the SI and ft·lbf/s forms using the same inputs, the zero-rate reduction, zero profile drag, identical mirrored cases, distinct left/right matched cases, and unavailable inputs. Test the calculated normalizations separately. |
| Conditional §11 comparison | Use the A-31 operating condition, controls and confirmed blade deck. Supply printed $T$ and matched steady flap angles explicitly. Initially replay $\lambda_i$ to isolate §11, then replace that replay with TMPE's thrust-conditioned inflow iteration. Hold back printed $P$, $Q$, and $C_P$ until comparison. Record the lift and profile terms separately and show every replayed input. |
| Coupled prediction | After adding the thrust/flap closure, hold back printed $T$, $C_T$, induced velocity, $C_d$, and operating flap/coning outputs as well. Check torque and power after the upstream residuals converge. Use the fixture conditions and printed precision to interpret differences. A-31 verifies reproduction of one GTRS trim case. Experimental validation requires a matched flight-test condition and shaft measurement definition. |

The interrupted run already completed the thrust-conditioned upstream check using eight active segments. Its retained results are below. The inflow solver took five iterations per side, and $\lambda\approx0.0611258$ compared with printed 0.0611. On the left it obtained $DN=3.08527$ MN, $Q_6=786.789$ kN, $K=1.86469$, $C_{df}=0.000896953$, and $(C_{S2},C_{C1},C_{C3})\approx(0.0431981,0.4790750,0.2476940)$.

| Quantity | Recovered left / right calculation | A-31 target |
| --- | --- | --- |
| Induced speed, ft/s | 13.67856 / 13.67853 | 13.6777 / 13.6776 |
| Blade $C_d$ | 0.01539846 / 0.01539845 | 0.015399 |
| Operating coning, deg | 2.484538 / 2.484538 | 2.2096 / 2.2096 |

The provisional zero-rate algebra in §1 gave about **171.63 profile hp and 192.68 lift hp**, or **364.31 hp** on the left with the A-31 flap angles treated as mast-axis inputs. The result is **176.09 hp below** the printed 540.4 hp. A term-by-term check reproduced that total. The first two lift terms contribute +654.71 hp and −437.51 hp, so their coefficient subscripts and normalization are especially important to verify. A-31 gives a total, so the two component values have no individual printed target. Check the A-32 transcription and the compatibility of the blade pitch and thrust/flap state before adjusting any coefficients. The explicit coning term is zero in this replay. [A-31 data and sign notes](<../MY_physics_engine/data(v.2)/xv15_hy_trim_benchmark.csv>) · [CR-166536 A-32](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=100)

## Baseline A-31 result

The benchmark modes now run the §11 candidate separately from the existing reference checks. The evaluator uses reported axial thrust and treats the printed steady flap angles as mast-axis inputs. It uses eight active blade segments for the default deck and reuses the TMPE inflow and blade-drag calculations. Printed power, torque, and power coefficient are withheld from the aerodynamic calculation. [Benchmark input and holdout path](../MY_physics_engine/xv15_trim_benchmark.py#L121)

| Quantity | Calculated, each rotor at shown precision | A-31 reference per rotor | Signed error |
| --- | ---: | ---: | ---: |
| Rotor shaft power | 364.313 hp (271.668 kW) | 540.4 hp | −32.58% |
| Rotor shaft torque | 3,248.58 ft·lbf (4,404.49 N·m) | 4,819 ft·lbf | −32.59% |

## A-31 verification and corrected result

The XV-15 deck lists a 1° zero-lift correction. The model had passed it as +1° signed incidence into the A-15 reference pitch, $\theta'_R=\theta_R+\alpha_{0L}$. The blade loader now supplies −1° signed incidence, which raises local aerodynamic pitch by 2° relative to the baseline at every active station. The integration still uses the eight active blade segments through $r/R=0.1333$ and the 42.6151° swashplate collective, which already includes the governor contribution under A-131. The reported 1° remains in the data table. [CR-166536 A-14–A-15](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=82) · [CR-166536 A-131](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=199) · [CR-166535 I-3](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166535_881.pdf#page=169)

- Direct midpoint integration of the spanwise sine and cosine moments, using 20,000 cells per segment, reproduced the analytic twist integration. Changing only the incidence sign raised $C_{S2}$ from 0.04319808 to 0.05461394 and the left lift/inflow contribution from 192.680 to 368.792 hp. In the separate CR-166535 hover example the same sign change moved the calculation from 849.48 to 1014.00 hp against a printed 1014 hp. Published data for the blade's NACA 64-208 tip section also give negative signed incidence at zero lift. [CR-166535 Figure 5-1](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166535_881.pdf#page=61) · [XV-15 blade sections, Table 2](https://ntrs.nasa.gov/api/citations/20250006476/downloads/Paper_Aviation2025_Garcia_AMA.pdf#page=14) · [NACA RM A7J23 Figure 19](https://ntrs.nasa.gov/api/citations/19930085755/downloads/19930085755.pdf#page=35)
- Expanding the A-32 flap squares gives the cross and squared rate terms in the indexed report. Evaluating the expansion independently with nonzero rates and cyclic reproduced both code contributions. The cyclic and pitch-flap terms have their own blade pitch coefficients. The indexed equation leaves a closing brace and the torque denominator glyph uncertain. The implementation uses $Q=P/\Omega$, as required by dimensions and confirmed using both the A-31 and hover shaft-power and torque pairs. [CR-166536 A-20–A-21](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=88) · [CR-166536 A-32](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=100) · [CR-166535 Figure 5-1](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166535_881.pdf#page=62)
- A-31 uses local wind-mast cyclic and flap angles. The benchmark uses A-21 for cyclic and inverts A-29 for the flap angles, treating the published flap values as mast-axis angles. Supplying those values directly in wind-mast axes changes shaft power by about 0.0013 hp. The fixture has zero rates, so $\Omega'=\Omega$ and the explicit coning and pitch-flap rate terms vanish. The coning spring unit remains unresolved for other operating points. [CR-166536 A-16–A-21](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=84) · [CR-166536 A-29](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=97)
- The A-22 drag-rise increment is floored at zero at A-31. With supplied thrust, the calculation gives advancing Mach 0.807998, raw drag rise −0.007506, and $C_d=0.01539846$ against the reported 0.8080, −0.00750, and 0.015399. Subtracting the deck's positive 0.85 onset Mach reproduces the negative raw rise. Adding it as shown in the indexed A-22 equation would reach the $C_d$ cap of 0.11. The A-32 profile term uses the published inflow and advance-ratio factors and contributes 171.634 hp on the left before and after the pitch correction. [CR-166536 A-20–A-22](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=88) · [CR-166536 A-32](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166536_882.pdf#page=100) · [CR-166537 A-31](https://rotorcraft.arc.nasa.gov/Publications/files/CR-166537_883.pdf#page=121)

The benchmark uses the printed axial thrust, steady flaps, and swashplate angles. It calculates induced inflow and blade drag. Changing the printed shaft power, torque, and power coefficient in the fixture leaves each calculated power and torque identical. [A-31 benchmark implementation](../MY_physics_engine/xv15_trim_benchmark.py#L121)

| Per rotor | Baseline | Corrected | A-31 reference | Corrected signed error |
| --- | ---: | ---: | ---: | ---: |
| Shaft power | 364.313 hp | 540.426 hp | 540.4 hp | +0.0048% |
| Shaft torque | 3,248.58 ft·lbf | 4,818.98 ft·lbf | 4,819 ft·lbf | −0.0005% |

Run the conditional GTRS software benchmark with `python3 MY_physics_engine/tiltrotor_modeling_physics_engine_TMPE.py --trim-benchmark`. An independent trim prediction still needs the coupled axial thrust update and steady flap forcing. Figure A-12 requires matched experimental conditions and aircraft trim.

# V4: Can passive morphing improve rapid gust response?

**17 October 2026 — computer experiment, not aerospace validation**

## Question and falsifiable hypothesis
Compare an actively controlled stiff wing with a passively compliant wing and a wing combining passive compliance with bounded active lift control. Keep the same cabin suspension in all three experimental modes. The rigid reference differs by fixing the cabin to the airframe. H1: a passively compliant + actively controlled wing lowers cabin RMS acceleration on *unseen* gusts without increasing the fraction of travel-limit violations relative to active-only. H0: it does not.

## The mechanical model
Incremental dynamics about level-trimmed flight; *one vertical dimension* and three lumped masses (wing, airframe, passenger capsule). The wing is connected by a spring-damper to the frame. The cabin is connected by another spring-damper and a bounded active force. Rigid reference includes the cabin mass in the airframe mass. Thus the reference does **not** omit the cabin's inertia.

Let `rw = yw - yf`, `rc = yc - yf` denote relative wing and cabin travel, respectively. Positions are deviations from the trimmed state; gravity and steady lift have been subtracted. Velocities use `vw = vf + rw_dot`, `vc = vf + rc_dot`.

    F_aero = K_g * (w_gust - v_w) + F_lift_control
    F_wing_mount = k_w * rw + c_w * rw_dot
    F_cabin_mount = -k_c * rc - c_c * rc_dot + F_cabin_control

    m_w * a_w = F_aero - F_wing_mount
    m_f * a_f = F_wing_mount - F_cabin_mount
    m_c * a_c = F_cabin_mount

    rw_ddot = a_w - a_f
    rc_ddot = a_c - a_f

For rigid reference, the cabin is welded to the frame, so `m_f` becomes `(m_f + m_c)`, `rc = 0`, and `a_c = a_f`.

The aerodynamic law is a *linear, unvalidated vertical wind-to-force proxy*, **not Navier–Stokes simulation, CFD, dynamic stall, or lift predicted from changing airfoil geometry**. Stiffer versus more compliant wing is an assumed difference in mount stiffness and damping—not a genuine manufactured metamaterial. The active controller commands an *incremental vertical lift force*; it does not change physical geometry. Aeroelastic bending-torsion flutter and lateral/rotational stability are absent.

## Reference inputs (hypothetical values)
- Wing mass 12 tonnes; airframe 55 tonnes; cabin 18 tonnes.
- Incremental aerodynamic coefficient 190 kN per (m/s) and aerodynamic damping 23 kN per (m/s).
- Stiff wing spring 48 MN/m; compliant wing spring 1.8 MN/m.
- Wing deflection screening limit 25 cm (not a validated structural limit).
- Cabin suspension frequency 0.72 Hz, damping ratio 0.35, travel screening limit 12 cm.
- Cabin force magnitude 24 kN, slew 420 kN/s, actuator response 0.065 s.
- Active wing lift control max 135 kN, slew 780 kN/s, response 0.085 s.
- Nominal sensing lag 0.045 s. Extra lag test adds 0.20 s. Dual actuator failure begins at 11 s.
- Model integrated by symplectic Euler with 0.01 s time steps for 22 s.

## Data generation
All synthetic scenarios use deterministic pseudorandom seeds, not real flight telemetry. The 200 training scenarios contain Gaussian-shaped vertical gust pulses. The 200 **unseen** scenarios use nonoverlapping seeds and include additional smooth shear and chirp-like variations. Further suites independently test 35% stronger gusts (stress), 0.20 s additional measurement delay, and simultaneous wing/cabin actuator shutdown. These are intended to exercise a workflow, **not** to cover all turbulence statistics or certify robustness.

## Primary unseen results (200 scenarios)
| Mode | Mean cabin RMS (m/s²) | 95th percentile peak (m/s²) | Cabin travel >12cm | Max wing displacement |
|---|---:|---:|---:|---:|
| Rigid reference | 0.9167 | 4.709 | 0 / 200 | 0.009 m |
| Active only | **0.6416** | 4.243 | 13 / 200 | 0.007 m |
| Passive only | 1.0657 | 5.247 | 49 / 200 | 0.233 m |
| Passive + active | 0.6710 | 4.326 | 16 / 200 | 0.180 m |

**Interpretation:** In this particular parameter set, active-only has a lower mean cabin RMS response than the hybrid. Passive-only can amplify rather than attenuate the response because mount natural frequency and cabin suspension interact. The hypothesis H1 is **not supported** by the tested parameterisation.

## Unseen outcome after training-only parameter sweep
A grid of 15 assumed structural stiffness/damping combinations was ranked using **50 training seeds** only (file `v4_material_training_grid.csv`). The selection objective was mean RMS plus fixed penalties for cabin and wing travel violations. The selected stiffness was 14 MN/m and damping ratio 1.0. On the 200 reserved unseen cases, its cabin RMS was **0.6463 m/s²** with **13/200** cabin travel failures. Original hybrid had 0.6710 and 16/200; active only had 0.6416 and 13/200. The tuned result approaches but does not beat active-only. A high damping ratio is a lumped-mount setting, not an established or manufacturable polymer property.

## Stress and failures
- Stress: active-only 1.0182 RMS (73/200 travel failures), hybrid 1.0601 (81/200).
- Additional sensor delay: active-only 0.8150 (19/200 failures), hybrid 0.8499 (22/200).
- Combined actuator failure: active-only 0.8809 (109/200 failures), hybrid 0.9317 (123/200).

A numerically detected travel-limit crossing **is not a physical simulation of a hard stop**. There is no impact/contact model: post-limit trajectories should be treated as invalid rather than predictions of occupant safety. Large travel-limit failure counts are reasons to reject these candidate controllers for further safety claims.

## Why this does not prove passive deformation cannot work
- Passive dynamics require careful *frequency-domain* design and may act differently for much shorter disturbances.
- Vertical motion alone omits torsional control, load redistribution and real airfoil camber optimization.
- The material is a fixed linear spring-damper, not nonlinear, viscoelastic, frequency-selective, or state-changing.
- There are no true fluid–structure interaction forces, model uncertainty, real actuator loads, structural limits, sensor noise, feedback stability verification, or electrical power budget.
- The real system must reject designs with unsafe structural strain, flutter, resonance, cabin-stop collisions or unmanageable mass/power overhead.

## Next experimental milestone
1. Build a 2-DOF wing pitch-plunge model with aeroelastic force data; verify eigenvalues/damping and flutter margins against benchmarks.
2. Add actual shape parametrization (camber, twist, spanwise flexibility) and calculate force with validated unsteady aero solvers.
3. Add non-linear viscoelastic material constitutive laws and damage/fatigue limits.
4. Model a cabin hard stop including energy absorption and maximum impact force.
5. Optimise structural and active-control parameters jointly on a training ensemble and report performance on entirely untouched validation sets.
6. Validate a benchtop wing/isolator prototype, then a wind tunnel; reserve any aviation safety claim until formal review.

## Academic integrity
These results were produced by executable Python code with invented model parameters. They are **not** measured improvements, proofs of the Navier–Stokes problem, new chemical composites, flight tests, or AI-trained controller research. The contribution is a reproducible exploration and a way to detect when a plausible idea fails a simplified test.

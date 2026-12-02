# V6 Research Notes — fail-safe restraint and energy-absorbing cabin coupling

**Date:** 20 October 2026  
**Status:** exploratory, synthetic, one-dimensional mechanics model  
**Evidence level:** numerical thought experiment with unit tests; **not evidence of an airworthy vehicle**.

## 1. Research question

Could a staged passive restraint installed between the load-bearing frame and the isolated passenger capsule reduce capsule overtravel following loss of active control, while avoiding excessive cabin accelerations?

**No design tested here satisfies all requirements.** The tuning winner improves the number of travel-constraint breaches, but some persist in severe and failure conditions. It also often increases the peak restraining forces relative to the nominal V6 layout.

## 2. Mechanical architecture

* Two independent relative vertical wing-panel coordinates `r_left` and `r_right`, constrained by springs/dampers to a translating rigid supporting frame. Their difference is not a physically validated roll coordinate.
* One cabin vertical relative coordinate `z = x_cabin - x_frame` suspended by a linear spring/damper plus bounded actuator.
* Aerodynamic gust excitation is proportional to relative vertical air velocity; this is **not** an airfoil, Reynolds-averaged Navier–Stokes solver, or turbulence spectrum validated against aircraft measurements.
* V6 preserves the V5 programmed wing stiffness/damping and lift-actuator heuristic. New V6 variants add passive two-stage restoring contact, and one variant also adds an early cabin-travel guard.
* Under `failure`, both active lift and cabin actuators are driven toward zero from 10 seconds onward. Passive spring/damper/stop forces remain. Force transfer to the frame is equal and opposite.

## 3. Reduced-order equations

For panel index `j=1,2`, with relative deflection `r_j=x_j - x_f`:

```
  m_panel * a_panel_j = F_aero_j - (k_j(t)*r_j + c_j(t)*r_dot_j)
  m_frame * a_frame = sum_j [k_j(t)*r_j + c_j(t)*r_dot_j] - F_cabin
  m_cabin * a_cabin = F_cabin

  F_cabin = -k_c*z - c_c*z_dot + u_c + F_passive_stop(z,z_dot)
  z_ddot  = a_cabin - a_frame

  F_aero_j = A * (wind_j - x_dot_panel_j) + bounded_lift_actuator_j
  c_j = 2 * zeta_j * sqrt(k_j * reduced_mass)
  k_c = m_cabin * (2*pi*f_c)^2
```

For each contact on the positive or negative side, let `q=|z|`, `v_out=max(0,sign(z)*z_dot)` and `x_soft=max(q-soft_start,0)`, analogously for hard onset:

```
  soft_elastic = k_soft * x_soft^2 / (x_soft + ramp_length)
  soft_damping = c_soft * v_out * x_soft / (x_soft + ramp_length)
  hard_elastic = k_hard * x_hard^2 / (x_hard + hard_ramp)
  hard_damping = c_hard * v_out * x_hard / (x_hard + hard_ramp)
  F_passive_stop = -sign(z) * (soft_elastic + soft_damping + hard_elastic + hard_damping)
```

The soft stage begins *before* the arbitrary 0.12 m trial stroke limit. The hard stage engages shortly before it. This is a penalty-force model: it **does not mathematically enforce** the 12 cm limit and does not capture real materials' hysteresis, wear, crush behavior, contact geometry, impact jerk, or fatigue. Values above 12 cm remain counted as violations even though a restraint is present. A portion of outward motion work is stored elastically, so it must not all be interpreted as dissipated heat.

**Numerics:** semi-implicit Euler update, 5 ms time step over 20 s. Unit tests include comparing one representative run at 5 ms and 2.5 ms (approx. 0.26% difference in RMS). This is **not** a complete numerical convergence study; step convergence under severe contact must be checked separately.

## 4. Synthetic experiments (200 paired gust seeds per suite)

The V5 reference and V6 versions use the **same generated wind histories**, so differences are conditional on modeled structural and control assumptions. Tests: `unseen`, `stress` (1.35x wind), `delay` (+0.2 s sensor lag), `failure` (power cutoff at 10 s). Parameter tuning used **40 disjoint failure-training seeds** and evaluated the candidate on separate 200-seed suites. The tuning target was an arbitrary weighted combination of acceleration, violations, P95 peak cabin acceleration and P95 restraint force; it is not a safety standard.

### Distilled results

| Metric | Coordinated V5 | V6 default | V6 tuned |
|---|---:|---:|---:|
| **Unseen: travel violations / 200** | 1 | 1 | **0** |
| **Stress: travel violations / 200** | 17 | 4 | **1** |
| **Delay: travel violations / 200** | 4 | **0** | **0** |
| **Power failure: travel violations / 200** | 112 | 48 | **12** |
| **Power failure: mean RMS cabin acceleration (m/s²)** | 0.8611 | 0.8643 | 0.8613 |
| **Power failure: P95 peak acceleration (m/s²)** | 7.800 | 8.702 | **7.656** |
| **Power failure: P95 peak restraint force (kN)** | 76.7 | 101.7 | 88.0 |

This is not a proof of safety. P95 peak force reaches many tens of kilonewtons in the toy model, and there are still travel violations in the holdout tests. The new design must also be compared against the V5 **fixed active** reference (84 power-failure overtravel cases and 6.956 m/s² P95 peak cabin acceleration), which illustrates that the design ranking depends strongly on what metric is prioritised.

## 5. What does the numerical result support?

It supports only this scoped statement: **with the chosen hypothetical parameters, early progressive restraints reduce the number of simulated cabin travel violations under the four defined gust suites.** It does not establish that an equivalent aircraft could be lighter, more comfortable, structurally viable or safer in aviation practice.

The failure-mode travel objective of 0/200 is **NOT MET** (12/200 in tuned version), and the required no-worse-than-fixed-active peak acceleration objective is **NOT MET** (7.656 vs 6.956 m/s²). The target of no more than 12 cm was arbitrarily chosen, not derived from cabin geometry, dynamic injury models or regulator guidance.

## 6. Major missing physics / verification needs

1. Six-degree-of-freedom fuselage and capsule motion (heave, sway, surge, roll, pitch, yaw) with realistic hinges and motion envelopes.
2. Dynamic load transfer between suspension anchor locations and a flexible, pressurised primary structure.
3. Actual actuator power electronics, redundancy, sensor bias/noise, rate limits, energy storage and failure propagation.
4. Material behavior: polymer creep, stiffness shift with temperature, hysteresis, fatigue, humidity, crash loads, flammability.
5. Aeroelastic bending/torsion flutter, high-fidelity CFD or wind tunnel, airfoil/planform deflection and aircraft stability.
6. Flight envelope gust specifications, seat/occupant dynamics, jerk, restraint injury criteria, and contact-force validation.
7. Uncertainty propagation, more trials, Monte Carlo statistical confidence and high-load tail sampling.
8. Numerical refinement in the contact regime, independent code verification, conservation/energy balance and alternative integrators.

A sensible next milestone is a **2D two-point suspension rig** with independently measured mass, damping and compression curves, followed by HIL before any flight-capable application. This remains a research project, not an approved engineering design.

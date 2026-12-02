# V5 — equations, assumptions, and critical findings

## Hypothesis

Variable, locally controlled mechanical impedance may reduce capsule-displacement violations while retaining acceptable occupant acceleration, under a physically constrained set of disturbances. The null hypothesis is that adding programmed material compliance offers no net benefit once peak acceleration, overtravel, force, energy, failure response, and mass are evaluated.

## State and coupling

For each of two illustrative wing panels `j` (left and right), let `r_j` be vertical panel motion relative to frame, `x_f` the frame displacement, and `z = x_c - x_f` the cabin motion relative to frame. There is **one cabin axis** and **one frame axis**. Although independent wing-panel gusts are modeled, **torque/roll and lateral/pitch/yaw dynamics are not**. This is NOT six degrees of freedom.

For time-dependent wing-panel stiffness `k_j(t)` and damping `c_j(t)`:

```
S_j = k_j(t) * r_j + c_j(t) * rdot_j
c_j(t) = 2 * zeta_j(t) * sqrt(k_j(t) * mu)
F_aero,j = A * [gust_j(t) - (xdot_f + rdot_j)] + L_j(t)
m_w * (xddot_f + rddot_j) = F_aero,j - S_j
m_f * xddot_f = S_left + S_right - F_cabin
m_c * xddot_c = F_cabin
F_cabin = -k_c*z - c_c(t)*zdot + u_c + F_stop
```

`mu` is an illustrative reduced mass; `L_j` is incremental controlled lift bounded by actuator force and slew rates. The model uses a linear aerodynamic force proxy `A` **instead of** the Navier–Stokes equations. For rigid-reference mode the cabin mass is included in the frame mass and `z=0` exactly.

**Contact:** `F_stop = -sign(z)*[k_stop*penetration + c_stop*max(0, outward_speed)]` only when `penetration = max(|z|-0.12,0)` is positive. This is a smooth-ODE-style stop proxy, **not** impact mechanics validated for a passenger capsule. A contact indicates a travel-limit violation, not a successful safety intervention.

## Programmable material rule

On each wing panel, the controller picks a desired stiffness based on local measured gust magnitude and relative wing deformation. It changes stiffness no faster than a predefined ramp and time constant. Damping ratio responds to local relative velocity and gust. The commanded parameter values stay inside prescribed bounds, but **structural integrity cannot be inferred from parameter bounds**. Following a power failure, stiffness/damping are held at their last values, and active lift and cabin control commands decay to zero through finite actuator dynamics. Adaptive cabin damping retains passive mechanical dissipation.

If `k_j` changes at non-zero deformation `r_j`, the instantaneous stored spring energy changes by:

```
Delta E_spring = 0.5 * Delta k_j * r_j^2
```

A *positive* change can require added energy. The model tracks that positive amount, plus idealised damper dissipation, rather than treating stiffness change as free. It does NOT track full actuator battery energy or thermal dissipation, or guarantee global passivity of a switched material.

## Experimental design and transparency

- 200 scenarios per suite, deterministically seeded, four modes and paired scenarios within each suite.
- Distinct train/unseen/stress/delay/failure seeds; synthetic Gaussian gust pulses with asymmetric components and a smooth shear-like disturbance, not recorded weather.
- Controller is **explicitly hand-written**, not machine learning, AI optimization, or proven model-predictive control. The tuning script uses a small brute-force parameter grid.
- `DT = 0.005 s` forward Euler / semi-implicit position integration. For one seed (9107), halving to 0.0025 s changed RMS by about 0.2%; other cases require convergence tests.
- 10 basic algorithm checks plus 2 additional batch/finite-response checks; code checks do not validate aerodynamic or structural physics.
- `batch_v5.py` vectorises the same state equations over all scenarios. The scalar reference `simulate()` is used for individual traces and cross-checks.

## Results

See the CSVs and V5 README for full numerical outcomes. On unseen held-out synthetic events, fixed active obtained 0.6102 m/s² mean RMS with 4/200 cabin overtravels; coordinated variable obtained 0.6230 m/s² with 1/200. On stress events, fixed active 0.9112 / 34 failures; coordinated 0.9165 / 17 failures. **That is a displacement-vs-comfort trade-off, not clear overall superiority.**

Failure scenario is decisive: coordinated variable reaches **112/200** overtravel scenarios and 0.8611 m/s² mean RMS, while rigid reference stays at zero capsule travel and 0.8280 m/s². Our current architecture cannot be called fail-safe. `peak_stop_force_N` and peak accelerations should be considered alongside mean RMS and counts.

A nine-option parameter sweep over 40 training seeds chose resting panel stiffness **8e6 N/m** and maximum damping ratio **1.2**, then evaluated 200 unseen seeds. It yielded 0.6211 m/s² and one travel violation. The baseline fixed-active remains lower RMS. Do not cherry-pick best holdout seeds or declare success from the improvement against the untuned coordinated variant.

## Missing engineering foundations (next steps)

1. Replace force proxies with verified unsteady aerodynamic coefficient models and ultimately coupled CFD–finite element methods.
2. Introduce six-axis aircraft dynamics, explicit roll/pitch torques from independent wing loads, and corresponding multi-axis cabin suspension geometry.
3. Design **truly passive fail-safe cabin restraints**, physically grounded impact/damper force curves, and system-level redundancy; test loss of electrical power, disconnected actuators, sensor errors, jammed stops, and asymmetric faults.
4. Characterize an actual organic/inorganic composite: strain rate, damping versus frequency and temperature, cyclic fatigue, delamination, moisture ageing, actuation energy, and manufacturability.
5. Perform robust optimisation with displacement and structural stress as constraints; use held-out stress sets and uncertainty quantification, not only mean acceleration.
6. Validate representative wing and suspension elements in laboratory tests and wind tunnels before interpreting the simulator as aircraft performance.

**Safety:** This is educational/scoping research. No passenger-safe performance, airworthiness, or new certified material is claimed.

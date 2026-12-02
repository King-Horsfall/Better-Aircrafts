# Aircraft V6 — Passive fail-safe cabin restraints

This is a **synthetic, reduced-order, one-dimensional research simulation** of a morphing two-panel wing/frame/suspended-cabin system. The model is not CFD, FEM, six-degree-of-freedom flight dynamics, tested material science, actual flight data, safety certification, or a trained AI.

## Fast start (macOS / VS Code / Codex)

From the extracted project root:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python failsafe_v6/failsafe_v6.py --suite unseen
python failsafe_v6/failsafe_v6.py --suite stress
python failsafe_v6/failsafe_v6.py --suite delay
python failsafe_v6/failsafe_v6.py --suite failure
python failsafe_v6/tune_v6.py
python failsafe_v6/plot_v6.py
python failsafe_v6/test_v6.py
```

Suite runs write `failsafe_v6/results_<suite>.csv`. The tuner writes `v6_training_grid.csv` and `v6_tuned_holdout.csv`. Chart script writes `v6_mean_acceleration.png`, `v6_overtravel.png`, `v6_p95_peak.png`, `v6_restraint_force.png`, and `v6_failure_trace.png`.

## What changed relative to V5

- **V5** contacts engage only **after** relative cabin movement exceeds 12 cm; their mathematical force has not been validated.
- **V6** models two-stage passive resilient restraints. A compliant stage starts at 5.5–7.5 cm (according to candidate); a firmer stage starts at 10.5–11 cm. The forces vary smoothly with compression and resist outward relative velocity. Forces are coupled to frame and cabin by equal/opposite reactions.
- An **early active guard** tries to reduce cabin displacement. Active wing/cabin actuators coast down after simulated power loss, but passive springs and bumpers remain.
- **Travel is not hard-clamped.** Any movement beyond 12 cm is counted as a failure of the trial travel constraint. Contact acceleration and 95th-percentile restraint forces are reported.
- V6 includes a **separate 40-scenario training search** for passive-stop parameters. The 200-scenario test sets are not used to select the tuned configuration. This is a modest grid search, not a trained ML controller or general-purpose optimisation.

## Experiment design

Each of four suites contains 200 paired random synthetic gust histories generated with fixed seeds. Failure means active cabin/morph control unavailable from t=10 s, with residual actuator force decaying under the assumed actuator model. The model is vertical-only; separate wing-panel vertical degrees of freedom do NOT constitute realistic roll/yaw motion.

**Comparison:** `rigid_reference`, `fixed_active` (V5), `coordinated_v5` (V5), `progressive_stops` (added passive stops only), and `v6_fail_safe` (added stops + early active guard). The tuned model is evaluated separately in `v6_tuned_holdout.csv`.

**Primary metrics:** per-scenario RMS cabin acceleration, peak acceleration, max cabin relative movement, number of scenarios with motion beyond 12 cm. **Important secondary metrics:** 95th-percentile peak restraint force; panel deflection; actuator force and work proxy. Model contact forces are speculative and could be incompatible with real materials or occupants.

## Safety qualification

No setting is proven safe. The 12 cm trial limit is an **arbitrary simulation design constraint**, not an airworthiness or injury criterion. Stopping the capsule abruptly can be worse for people than permitting a greater displacement. Seat/restraint loads, jerk, crash pulses, aeroservoelastic flutter, 6-DOF moments, real contacts, fatigue, heat, energy, and power failure modes are missing.

Do not use this model to design or build a flight vehicle without independent qualified aero/structural engineering and experimental validation.

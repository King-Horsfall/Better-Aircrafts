# V5 — programmable stiffness, damping and cabin isolation

**Status:** Reproducible *synthetic research prototype*, **not** CFD, FEM, a certified flight controller, a material discovery or real-world aircraft performance. **No machine-learning model was trained.** The material laws are illustrative, not experimentally measured. No design here is established safe for passengers.

## The experiment

An outer aerodynamic layer is approximated by **two separate vertical wing-panel masses**, each connected to a shared load-bearing frame. A passenger capsule is suspended on a spring/damper and bounded active actuator, with simplified unilateral contact stops at the **12 cm trial travel limit**. The left and right panels can independently change *effective* stiffness and damping using a deterministic local feedback rule. Aerodynamic gust forces and active lift are linear force proxies. There is **no roll/pitch/yaw**, fluid-structure CFD, variable airfoil geometry, validated fatigue/flutter calculation, actuator thermal/power model or certification analysis.

Four configurations use **matched synthetic gusts** and consistent masses:

1. `rigid_reference`: stiff wing panels; cabin fixed to frame; no active lift.
2. `fixed_active`: stiff wing panels; bounded gust-compensating lift + active cabin isolator.
3. `variable_stiffness`: independently varying panel stiffness AND damping; active cabin isolator; no lift cancellation.
4. `coordinated_variable`: independently varying panel stiffness+damping, bounded lift cancellation and adaptive cabin damping, with a shared active cabin isolator.

`variable_stiffness` is a legacy short name: it changes *both* stiffness and damping. A high stiffness is never assumed intrinsically safe; its physical feasibility remains unproven.

## Quick start — macOS / VS Code

In the extracted `Programmable_Aircraft_Project` folder:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python programmable_v5/programmable_v5.py --suite unseen
python programmable_v5/programmable_v5.py --suite stress
python programmable_v5/programmable_v5.py --suite delay
python programmable_v5/programmable_v5.py --suite failure
python programmable_v5/plot_v5.py
python programmable_v5/tune_v5.py
python -m unittest discover -s programmable_v5 -p 'test_v5.py' -v
```

A virtual environment created for V4 may be reused if you are working in the **same folder**, but create a new one if the extracted V5 folder does not have `.venv`. If `python` is not found, use `python3` after activating the environment.

### Suite definitions

- `unseen` — 200 held-out synthetic asymmetric gust scenarios; not used for material tuning.
- `stress` — a *different* 200-seed set with 35% stronger modeled wind pulses, **not** an aviation certified storm envelope.
- `delay` — a different 200-seed set with +0.20 seconds of modeled gust-sensing delay.
- `failure` — a different 200-seed set where commanded active systems are disabled at 10 seconds; passive elements and contacts remain.
- `train` — distinct seeds reserved for parameter tuning.

All runs are deterministic at a fixed version, time step and parameters. The CSVs contain **one row per design per scenario** (800 rows per suite). `plot_v5.py` creates `v5_acceleration.png`, `v5_travel_failures.png`, and `v5_one_gust_trace.png`.

## Reproducible result summary (200 seeds per suite; time step = 0.005 s)

Mean RMS cabin acceleration in **m/s²**, followed by cases exceeding 12 cm out of 200:

| Suite | Rigid | Fixed active | Variable material | Coordinated variable |
| --- | ---: | ---: | ---: | ---: |
| Unseen | 0.8661 (0) | **0.6102 (4)** | 0.9815 (33) | 0.6230 (**1**) |
| Stress | 1.1223 (0) | **0.9112 (34)** | 1.3016 (123) | 0.9165 (**17**) |
| Delay | 0.8411 (0) | **0.7646 (14)** | 0.9560 (40) | 0.7871 (**4**) |
| Failure | **0.8280 (0)** | 0.8076 (84) | 0.9886 (101) | 0.8611 (**112**) |

During the failure suite the fixed-active design has *slightly lower mean acceleration*, but its high peaks and overtravel make it unacceptable. The coordinated material design is **worse** than fixed active after loss of power. In this experiment, none of the isolated-cabin architectures can be regarded as fail-safe.

**Tuning:** A fixed nine-point grid (three rest stiffness values by three maximum damping ratios) was evaluated on **40 training seeds**. The selected configuration was then measured on **200 held-out unseen seeds**, without modifying the choice. It moved the coordinated-design mean acceleration from **0.6230 to 0.6211 m/s²**, with **one travel violation** in each. Fixed active remains lower at **0.6102 m/s²**; no breakthrough or safety demonstration.

**Mechanical stops:** Contact-stop force is modeled as a nonlinear spring and outward-velocity damper that engages after 12 cm. The results explicitly count any 12 cm crossing as a failure, even if the stop reduces the excursion. An idealized stop does not prove passenger safety; check the `peak_stop_force_N` and `peak_cabin_ms2` columns for impact penalties.

**Numerical note:** An initial coarse time step of 0.0125 s caused large unphysical numerical divergence for a tuned configuration on three holdout disturbances. Results were regenerated at **0.005 s**. A one-seed convergence check against 0.0025 s showed differences of ~0.21–0.22% in RMS acceleration for fixed-active and coordinated modes. This is NOT a systematic convergence study over all seeds and parameters.

**Energy proxy:** `material_positive_modulation_work_J` is positive spring-energy change from increasing `k` while deflected; `material_damping_dissipation_J` integrates `c * (relative speed)^2`; `absolute_actuator_work_proxy_J` accumulates absolute mechanical work. These are **not** electrical power, heat, actuator efficiency or total energy conservation budgets.

Read `RESEARCH_NOTES_V5.md` for the equations and future research priorities.

# NEW — V5: Programmable material and coordinated cabin isolation

Start with **`programmable_v5/README.md`**. V5 includes a two-panel shell/frame/cabin vertical model, constrained stiffness/damping adjustment, a modeled contact stop, four 200-scenario suites, comparative charts, parameter tuning and unit checks. The synthetic coordinated configuration has fewer cabin travel violations than fixed active under unseen/stress/delay gusts, but worse failure performance and slightly worse RMS acceleration. **Not CFD, a trained AI model, or evidence of a safer real airplane.**

Run:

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

---

# New: Version 4 — Passive vs Active Morphing

See **`passive_active_v4/README.md`** for commands, plots, code, the reproducible parameter search, and `RESEARCH_NOTES_V4.md`. Important: V4 finds that active-only control outperformed the current passive+active hybrid on held-out synthetic gusts; no physical aircraft performance is claimed. The older V3 package is included unchanged.

---

# Programmable Aircraft Research — Downloadable Project

This archive contains the working research proposal, illustrative aircraft concept diagrams, a shape-search surrogate and a **new runnable toy comparison** of a rigid cabin, a passive mechanical suspension, and a hybrid mechanical/electromagnetic-style controlled suspension.

## What's included

- `research/Adaptive_Programmable_Aircraft_Research_Proposal.pdf`: master's-level research proposal with governing equations, synthetic results and limitations.
- `concept_images/`: three AI-generated engineering concept illustrations. **Concept art only; not a validated manufactured aircraft.**
- `shape_search/shape_search.py` and `aircraft_shape_search_results.csv`: 100,000-point illustrative family search with user-selected scoring assumptions. **Not CFD or a real aerodynamic performance comparison.**
- `suspension_experiment/hybrid_suspension_test.py`: reproducible one-dimensional base-excitation experiment comparing three cabin connection approaches. **Not a trained AI or validated flight model.**
- `suspension_experiment/suspension_results.csv`: outputs from the included test.

## Run on your MacBook

1. Double-click the ZIP to extract it, then open **Terminal**.
2. Type `cd ` (with a space), drag the extracted `Programmable_Aircraft_Project` folder onto the Terminal window and press Return.
3. Run:

   ```bash
   python3 -m venv .venv
   source .venv/bin/activate
   python3 -m pip install -r requirements.txt
   python3 suspension_experiment/hybrid_suspension_test.py
   python3 shape_search/shape_search.py
   ```

Python 3.10 or newer is recommended. Outputs are CSV files that open in Numbers or Excel.

## What the suspension model DOES and DOES NOT test

It assumes the aircraft has a morphing outer shell, a load-bearing intermediate frame, and a separately supported passenger cabin. It supplies **frame acceleration** as an externally imposed gust disturbance and models only the cabin's **one-dimensional relative displacement and acceleration**. The mechanical system is a spring-damper; the hybrid system adds a bounded, idealized skyhook-like electromagnetic actuator. The model does **not** simulate outer-shell morphing, aerodynamic loads, six-axis attitude, cabin pressure, attachment failure, passenger physiology, or material fatigue. No levitation gap, coil heating or power draw is computed.

Suspension mass, stroke, actuator force and disturbance envelopes must eventually be derived from a real reference aircraft. If the relative travel exceeds 0.12 m in any event, that design **fails a trial stroke constraint**, regardless of any reduction in acceleration; this model does **not** apply a physical end-stop impulse and cannot predict injury risk.

## Next research steps

1. Select an actual reference airframe mass distribution and load-bearing frame geometry.
2. Add a six-degree-of-freedom cabin dynamics model with measured actuator bandwidth, sensor delay, and failsafe supports.
3. Model outer-shell morphing with coupled finite-element and CFD methods.
4. Optimise acceleration, maximum stroke, power, structural load, and failure risk simultaneously on held-out disturbance ensembles.
5. Independently verify the solver before considering hardware.

**Scientific integrity:** All currently reported improvements are conditional on toy assumptions and **must not** be presented as demonstrated improvements in real aircraft safety.

## NEW: Version 2 constrained-lookahead controller (17 October 2026)

`hybrid_suspension_v2.py` adds **short-horizon relative-position extrapolation**, a soft travel guard, and actuator saturation. The outer morphing shell remains an *assumption*, not an explicitly simulated structure. The controller does not implement optimisation-based model predictive control, nor does it learn from data; it is a transparent heuristic to establish a reproducible benchmark.

Run from the project root:

```bash
python suspension_experiment/hybrid_suspension_v2.py
python suspension_experiment/plot_v2_results.py
python suspension_experiment/hybrid_suspension_v2.py --seed-start 4000 --gust-scale 1.25 --output suspension_experiment/stress_v2_results.csv
python suspension_experiment/hybrid_suspension_v2.py --failure-at 15 --output suspension_experiment/failure_v2_results.csv
```

**Reference results (200 original disturbances, seeds 1000–1199):**

| Method | Mean cabin RMS (m/s²) | P95 peak (m/s²) | Maximum relative movement | Cases exceeding 12 cm |
|---|---:|---:|---:|---:|
| Rigid | 0.6115 | 4.0551 | 0 cm | 0/200 |
| Passive | 0.5951 | 4.2716 | 22.0 cm | 43/200 |
| Original hybrid | 0.4417 | 3.1297 | 17.4 cm | 29/200 |
| V2 travel-guard hybrid | 0.4277 | 3.5887 | 10.8 cm | 0/200 |

**Stress and failure results:** For 200 different synthetic disturbances (seeds 4000–4199) at 1.25x acceleration, V2 exceeds 12 cm once (1/200, maximum 13.9 cm). With the active actuator switched off at 15 s in the original disturbances, V2 exceeds 12 cm in 25/200 cases (maximum 20.4 cm). The model has *no physical hard stops*: a travel limit violation is a flagged failure, not silently clipped motion. Increasing force authority, adding bump stops, or retuning control requires further design, and must be weighed against forces and injuries.

**Interpreting the trade-off:** V2 cuts average RMS acceleration ~3.2% relative to the original hybrid and keeps the original tests inside 12 cm, but increases the P95 peak acceleration (3.59 vs 3.13 m/s²). Zero violations in a finite synthetic test set is **not a safety guarantee**. The simplified controller assumes ideal instantaneous knowledge of cabin and frame velocity; true sensor, actuator, power, heat and failure dynamics are missing. The assumed actuator acceleration cap of 1.6 m/s² corresponds to 32 kN for an illustrative 20-tonne capsule, excluding the passive load path. The force and travel numbers are **not** a feasible certified suspension specification.

**Next experiments:** Introduce 6-DOF motions and attachment geometry; include time delay, saturation rate, suspension stiffness changes, physical hard-stop/contact forces, fatigue and system-level failure modes; use a validated aerodynamic disturbance envelope and independent held-out scenarios. Only after that consider a learning policy under a separate verified safety supervisor.

## NEW: Version 3 — Coupled outer shell and passenger capsule (17 October 2026)

We now compare all four architectures: rigid, morphing shell only, suspended cabin only, and both systems combined. The morphing shell is deliberately modelled as a **hypothetical acceleration-equivalent aerodynamic compensator**, rather than claiming CFD or real morphological geometry. Measurements and actuation include finite delays/rate limits. Reported model gains do not establish flight safety.

Run these in VS Code **from the extracted project root**, with your `.venv` active:

```bash
python3 coupled_v3/coupled_aircraft_v3.py --suite nominal
python3 coupled_v3/coupled_aircraft_v3.py --suite stress
python3 coupled_v3/coupled_aircraft_v3.py --suite failure
python3 coupled_v3/coupled_aircraft_v3.py --suite delay
python3 coupled_v3/plot_v3.py
python3 -m unittest discover -s coupled_v3 -p 'test_*.py' -v
```

Plots are created as `coupled_v3/v3_nominal_comparison.png`, `coupled_v3/v3_robustness.png`, and `coupled_v3/v3_trace.png`. Open `coupled_v3/RESEARCH_NOTES.md` for equations, assumptions, exact numerical results, and risk analysis. The original V1/V2 experiments, shape search, illustrations, and PDF research proposal remain available in the same archive.

## Version 6 — fail-safe cabin restraint exploration

See [`failsafe_v6/README.md`](failsafe_v6/README.md). Run `python failsafe_v6/failsafe_v6.py --suite failure` and `python failsafe_v6/test_v6.py`. V6 uses nonlinear passive progressive restraints and publishes both successful and unsuccessful synthetic cases.

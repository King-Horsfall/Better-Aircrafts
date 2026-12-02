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

# Aircraft V4 — passive / active / hybrid deformation

V4 adds a **1D physically coupled wing–frame–cabin experiment** to the earlier V1–V3 projects. It compares:

- `rigid_reference`: stiff wing and rigidly attached cabin (cabin mass counted in airframe inertia)
- `active_only`: stiff wing, bounded aerodynamic control force, same suspended-cabin control
- `passive_only`: softer/damped wing, same suspended cabin, no wing active control
- `hybrid`: softer/damped wing plus bounded aerodynamic control, same suspended cabin

### Set up on macOS / VS Code

From the extracted `Programmable_Aircraft_Project` folder:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

### Run the experiments

```bash
python passive_active_v4/passive_active_v4.py --suite unseen
python passive_active_v4/passive_active_v4.py --suite stress
python passive_active_v4/passive_active_v4.py --suite delay
python passive_active_v4/passive_active_v4.py --suite failure
python passive_active_v4/plot_v4.py
python passive_active_v4/test_v4.py
```

Run the OPTIONAL material parameter grid search (50 training seeds, 200 unseen seeds):

```bash
python passive_active_v4/tune_material_v4.py
```

Outputs are CSV files in `passive_active_v4/` and three PNG figures. Results reproducible under the supplied environment and seeds. `--scenarios 20` runs a faster smoke test; use `--scenarios 200` for the baseline comparisons.

**READ `RESEARCH_NOTES_V4.md` before interpreting numbers.** These are arbitrary model parameters, not real aircraft predictions. The assumed morph control force is NOT aerodynamics resulting from a simulated shape change. Violations of 12 cm cabin travel and 25 cm wing flex are *flagged, not stopped by a physical contact model*. The analysis does not calculate aircraft flutter or certification safety.

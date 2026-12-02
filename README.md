# Better Aircrafts

Exploratory Python models of aircraft morphing concepts and passenger cabin suspension. This repository preserves six project snapshots, including research notes, concept illustrations, synthetic result datasets, and plots.

Start with [the latest snapshot](Programmable_Aircraft_Project-6/README.md), which includes the V6 fail-safe cabin restraint exploration alongside earlier experiments.

## Project snapshots

| Directory | Contents |
| --- | --- |
| `Programmable_Aircraft_Project/` | Original project snapshot |
| `Programmable_Aircraft_Project 2/` | Second project snapshot |
| `Programmable_Aircraft_Project 3/` | Third project snapshot |
| `Programmable_Aircraft_Project 4/` | Fourth project snapshot |
| `Programmable_Aircraft_Project-5/` | Fifth project snapshot |
| `Programmable_Aircraft_Project-6/` | Latest snapshot, including V6 |

The snapshots are retained as supplied; each has its own README and dependency list.

## Getting started

Use Python 3.10 or newer. From the repository root:

```bash
cd Programmable_Aircraft_Project-6
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python failsafe_v6/test_v6.py
```

Follow the snapshot README for experiment and plotting commands. Some commands regenerate the checked-in CSV results and PNG plots.

## Research limitations

These are simplified synthetic research models, not CFD, validated flight models, or evidence of improved real aircraft safety. Concept illustrations are not validated aircraft designs. Read the individual research notes for assumptions, constraints, and unsuccessful cases.

## Repository contents

Source code, research documents, result CSVs, and images are versioned. Local Python environments, caches, credentials, macOS metadata, and bundled project ZIP copies are excluded by `.gitignore`.

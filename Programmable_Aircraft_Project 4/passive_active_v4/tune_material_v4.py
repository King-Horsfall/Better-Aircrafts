#!/usr/bin/env python3
"""Predeclared grid search on training seeds only; held-out unseen seeds used only afterward.
This is deterministic material-parameter optimisation, not AI or physical testing.
"""
import csv
from dataclasses import replace
from pathlib import Path
from statistics import mean
from passive_active_v4 import Model, simulate, gust_series
HERE=Path(__file__).resolve().parent
SEARCH_STIFFNESS=[0.8e6,1.8e6,3.5e6,7e6,14e6]
SEARCH_DAMPING=[.35,.65,1.0]
TRAIN_SEEDS=list(range(1000,1050))
HOLDOUT_SEEDS=list(range(9000,9200))

rows=[]
for k in SEARCH_STIFFNESS:
    for d in SEARCH_DAMPING:
        params=replace(Model(),compliant_wing_N_per_m=k,compliant_wing_zeta=d)
        outputs=[simulate(gust_series(s,'train'), 'hybrid',params) for s in TRAIN_SEEDS]
        avg=mean(o['rms_cabin_acc_ms2'] for o in outputs)
        cf=sum(o['cabin_travel_failure'] for o in outputs)
        wf=sum(o['wing_deflection_failure'] for o in outputs)
        # Penalize exceeding constraints; keep tuning objective explicitly visible
        loss=avg + .6*(cf/len(outputs)) + 1.0*(wf/len(outputs))
        rows.append({'stiffness_N_per_m':k,'damping_ratio':d,'train_mean_rms':avg,
                     'train_cabin_violations':cf,'train_wing_violations':wf,'train_loss':loss})

rows.sort(key=lambda r:r['train_loss'])
with (HERE/'v4_material_training_grid.csv').open('w',newline='') as f:
    writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
best=rows[0]
params=replace(Model(),compliant_wing_N_per_m=best['stiffness_N_per_m'],compliant_wing_zeta=best['damping_ratio'])
heldout=[]
for seed in HOLDOUT_SEEDS:
    w=gust_series(seed,'unseen')
    for mode,p in [('active_only',Model()),('hybrid_original',Model()),('hybrid_tuned',params)]:
        out=simulate(w,'hybrid' if mode.startswith('hybrid') else mode,p)
        out['variant']=mode;out['scenario_seed']=seed;heldout.append(out)
with (HERE/'v4_material_heldout_results.csv').open('w',newline='') as f:
    writer=csv.DictWriter(f,fieldnames=list(heldout[0]));writer.writeheader();writer.writerows(heldout)
print('Tuned on 50 training seeds. Holdout not used for parameter selection.')
print('Best stiffness:',best['stiffness_N_per_m'],'N/m | damping ratio:',best['damping_ratio'])
for mode in ('active_only','hybrid_original','hybrid_tuned'):
    r=[row for row in heldout if row['variant']==mode]
    print(f'{mode:19} RMS={mean(x["rms_cabin_acc_ms2"] for x in r):.4f}m/s²  '
          f'cabin_fails={sum(x["cabin_travel_failure"] for x in r)}/200  '
          f'wing_fails={sum(x["wing_deflection_failure"] for x in r)}/200')
print('Saved parameter grid and held-out results CSV files.')

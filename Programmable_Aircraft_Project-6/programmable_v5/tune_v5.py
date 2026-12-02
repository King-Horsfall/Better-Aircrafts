#!/usr/bin/env python3
"""Prespecified 9-option grid search on TRAIN only; evaluate on unseen holdout.
This is parameter tuning, NOT AI training. The held-out seeds cannot select parameters.
"""
from dataclasses import replace
from pathlib import Path
from statistics import mean
from programmable_v5 import Model,HERE,wind_scenario,write_csv
from batch_v5 import batch_simulate
import numpy as np

TRAIN=list(range(1100,1140))
HOLDOUT=list(range(9100,9300))
CANDIDATES=[(r,z) for r in (3e6,5e6,8e6) for z in (.55,.95,1.20)]
grid=[]
train_winds=np.stack([wind_scenario(s,'train') for s in TRAIN])
holdout_winds=np.stack([wind_scenario(s,'unseen') for s in HOLDOUT])
for k_rest,zmax in CANDIDATES:
    p=replace(Model(),variable_k_rest_Npm=k_rest,variable_zeta_max=zmax)
    values=batch_simulate(train_winds,'coordinated_variable',p)
    rms=mean(x['mean_rms_cabin_ms2'] for x in values)
    violations=sum(x['cabin_overtravel'] for x in values)
    panels=sum(x['panel_overtravel'] for x in values)
    # Trade-off objective declared before evaluating holdout, not tuned on holdout
    loss=rms+.8*violations/len(values)+.8*panels/len(values)
    grid.append(dict(k_rest_Npm=k_rest,zeta_max=zmax,train_rms=rms,
                     train_cabin_violations=violations,train_panel_violations=panels,
                     train_loss=loss))
grid.sort(key=lambda row:row['train_loss'])
write_csv(grid,HERE/'v5_training_grid.csv')
w=grid[0]
chosen=replace(Model(),variable_k_rest_Npm=w['k_rest_Npm'],variable_zeta_max=w['zeta_max'])
held=[]
for name,mode,param in [('fixed_active','fixed_active',Model()),
                        ('coordinated_default','coordinated_variable',Model()),
                        ('coordinated_tuned','coordinated_variable',chosen)]:
    for seed,out in zip(HOLDOUT,batch_simulate(holdout_winds,mode,param)):
        out.update(variant=name,seed=seed)
        held.append(out)
write_csv(held,HERE/'v5_tuned_holdout.csv')
print('Tuned only on 40 training seeds; evaluated 200 different held-out seeds.')
print('Best:',w)
for name in ['fixed_active','coordinated_default','coordinated_tuned']:
    subset=[x for x in held if x['variant']==name]
    print(f'{name:22s} RMS={mean(x["mean_rms_cabin_ms2"] for x in subset):.4f} m/s²  '
          f'cabin failures={sum(x["cabin_overtravel"] for x in subset)}/200  '
          f'panel failures={sum(x["panel_overtravel"] for x in subset)}/200')
print('Saved: v5_training_grid.csv and v5_tuned_holdout.csv')

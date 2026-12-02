#!/usr/bin/env python3
"""Small pre-registered-style V6 grid search: train and holdout seeds never overlap."""
from __future__ import annotations
from dataclasses import replace, asdict
from itertools import product
from pathlib import Path
import csv
import numpy as np
from failsafe_v6 import (Model,V6Stops,N,DT,wind_scenario,batch_simulate_v6,
                         run_suite, report, save, HERE)

def scored(rows):
    r=np.array([x['mean_rms_cabin_ms2'] for x in rows])
    peak=np.array([x['peak_cabin_ms2'] for x in rows])
    overs=np.array([x['cabin_overtravel'] for x in rows])
    force=np.array([x['peak_restraint_force_N'] for x in rows])
    # Explicitly subjective compromise, not a certification criterion
    return float(np.mean(r)+.040*np.sum(overs)/len(overs)*100+
          .06*np.percentile(peak,95)+.0015*np.percentile(force,95)/1000)

def main():
    fail_p=replace(Model(),fail_active_at_s=10.)
    failwind=np.stack([wind_scenario(50100+i,'failure') for i in range(40)])
    # Trade off passive compliant capture and high-force limiting. Keep nominal
    # V6 active guard unchanged so the comparison isolates the restraint design.
    configs=list(product((.055,.065,.075),(.55e6,1.10e6,2.0e6),(2.2e6,4.0e6),(.6,)))
    candidates=[]
    for start,ksoft,khard,_ in configs:
        s=V6Stops(soft_start_m=start,soft_k_Npm=ksoft,hard_k_Npm=khard,
                  hard_start_m=.105 if start<.070 else .110)
        rows=batch_simulate_v6(failwind,'v6_fail_safe',fail_p,s)
        entry={'start_m':start,'soft_k_Npm':ksoft,'hard_k_Npm':khard,
              'hard_start_m':s.hard_start_m,'train_failure_rms':np.mean([r['mean_rms_cabin_ms2'] for r in rows]),
              'train_failure_p95peak':np.percentile([r['peak_cabin_ms2'] for r in rows],95),
              'train_failure_violations':sum(r['cabin_overtravel'] for r in rows),
              'train_failure_p95force_kN':np.percentile([r['peak_restraint_force_N'] for r in rows],95)/1000,
              'train_score':scored(rows)}
        candidates.append(entry)
    candidates.sort(key=lambda x:x['train_score'])
    with (HERE/'v6_training_grid.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=candidates[0].keys());w.writeheader();w.writerows(candidates)
    winner=candidates[0]
    s=V6Stops(soft_start_m=winner['start_m'],soft_k_Npm=winner['soft_k_Npm'],
              hard_k_Npm=winner['hard_k_Npm'],hard_start_m=winner['hard_start_m'])
    print('Selected using 40 disjoint synthetic failure-training scenarios:',winner)
    evaluations=[]
    for suite in ('unseen','stress','delay','failure'):
        p=Model()
        if suite=='delay':p=replace(p,extra_delay_s=.20)
        if suite=='failure':p=replace(p,fail_active_at_s=10.)
        winds=np.stack([wind_scenario(i,suite) for i in range(
                {'unseen':9100,'stress':19100,'delay':29100,'failure':39100}[suite],
                {'unseen':9100,'stress':19100,'delay':29100,'failure':39100}[suite]+200)])
        for mode,settings in [('v6_default',V6Stops()),('v6_tuned',s)]:
            rows=batch_simulate_v6(winds,'v6_fail_safe',p,settings)
            summary={'suite':suite,'design':mode,'mean_rms_ms2':float(np.mean([a['mean_rms_cabin_ms2'] for a in rows])),
                     'p95_peak_ms2':float(np.percentile([a['peak_cabin_ms2'] for a in rows],95)),
                     'travel_fails':sum(a['cabin_overtravel'] for a in rows),
                     'max_travel_m':float(max(a['max_cabin_travel_m'] for a in rows)),
                     'p95_stop_force_kN':float(np.percentile([a['peak_restraint_force_N'] for a in rows],95)/1000)}
            evaluations.append(summary)
            print(summary)
    with (HERE/'v6_tuned_holdout.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=evaluations[0].keys());w.writeheader();w.writerows(evaluations)

if __name__=='__main__': main()

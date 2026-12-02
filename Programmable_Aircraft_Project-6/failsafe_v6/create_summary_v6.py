#!/usr/bin/env python3
"""Summarise the fixed 200-scenario suites and the independent holdout sweep."""
from __future__ import annotations
from pathlib import Path
import csv
import numpy as np
HERE=Path(__file__).parent
out=[]
for suite in ('unseen','stress','delay','failure'):
    with (HERE/f'results_{suite}.csv').open() as f: rows=list(csv.DictReader(f))
    for mode in ('rigid_reference','fixed_active','coordinated_v5','progressive_stops','v6_fail_safe'):
        r=[x for x in rows if x['mode']==mode]
        stopcol='peak_restraint_force_N' if mode in ('progressive_stops','v6_fail_safe') else 'peak_stop_force_N'
        out.append({'suite':suite,'mode':mode,'scenarios':len(r),
                    'mean_rms_acceleration_mps2':np.mean([float(x['mean_rms_cabin_ms2']) for x in r]),
                    'p95_peak_acceleration_mps2':np.percentile([float(x['peak_cabin_ms2']) for x in r],95),
                    'max_travel_m':max(float(x['max_cabin_travel_m']) for x in r),
                    'travel_failures':sum(int(x['cabin_overtravel']) for x in r),
                    'p95_peak_stop_force_kN':np.percentile([float(x[stopcol] or 0)/1000 for x in r],95),
                    'source':'unmodified 200-scenario suite'})
with (HERE/'v6_tuned_holdout.csv').open() as f:
    for r in csv.DictReader(f):
        if r['design']!='v6_tuned':continue
        out.append({'suite':r['suite'],'mode':'v6_tuned','scenarios':200,
                    'mean_rms_acceleration_mps2':float(r['mean_rms_ms2']),
                    'p95_peak_acceleration_mps2':float(r['p95_peak_ms2']),
                    'max_travel_m':float(r['max_travel_m']),
                    'travel_failures':int(r['travel_fails']),
                    'p95_peak_stop_force_kN':float(r['p95_stop_force_kN']),
                    'source':'held-out evaluation after 40-seed training'})
with (HERE/'v6_summary.csv').open('w',newline='') as f:
    w=csv.DictWriter(f,fieldnames=out[0].keys());w.writeheader();w.writerows(out)
print('Wrote summary for',len(out),'mode/suite combinations')

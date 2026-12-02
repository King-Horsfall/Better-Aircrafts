#!/usr/bin/env python3
"""Plot output from the baseline and Version 2 toy cabin-suspension simulator."""
from pathlib import Path
import csv
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
f = HERE / 'suspension_v2_results.csv'
with f.open(newline='') as handle:
    rows = list(csv.DictReader(handle))
modes = ['rigid','passive','hybrid','v2']
values = []
for mode in modes:
    subset=[x for x in rows if x['mode']==mode]
    values.append(np.mean([float(x['rms_cabin_acc_ms2']) for x in subset]))
plt.figure(figsize=(7.2,4.3))
plt.bar(modes,values)
plt.ylabel('Mean RMS cabin acceleration (m/s²)')
plt.title('Illustrative cabin-isolation model: 200 scenarios')
plt.grid(axis='y',alpha=.2)
plt.tight_layout()
out=HERE/'v2_rms_comparison.png'
plt.savefig(out,dpi=175)
plt.close()
print('Saved:',out)

max_travel=[]
for mode in modes:
    subset=[x for x in rows if x['mode']==mode]
    max_travel.append(100*np.max([float(x['maximum_relative_travel_m']) for x in subset]))
plt.figure(figsize=(7.2,4.3))
plt.bar(modes,max_travel)
plt.axhline(12,linestyle='--',label='12 cm trial limit')
plt.ylabel('Worst relative cabin movement (cm)')
plt.title('Illustrative cabin-displacement limit check')
plt.legend()
plt.grid(axis='y',alpha=.2)
plt.tight_layout()
out=HERE/'v2_travel_comparison.png'
plt.savefig(out,dpi=175)
plt.close()
print('Saved:',out)

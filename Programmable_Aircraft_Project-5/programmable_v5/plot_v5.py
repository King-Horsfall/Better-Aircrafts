#!/usr/bin/env python3
"""Create V5 plots from experiment CSVs; rerun simulation first if needed."""
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from programmable_v5 import HERE,MODES,Model,simulate,wind_scenario
SUITES=['unseen','stress','delay','failure']
records={}
for suite in SUITES:
    path=HERE/f'results_{suite}.csv'
    if not path.exists():raise SystemExit(f'Missing {path}; run python programmable_v5.py --suite {suite}')
    with path.open(newline='') as f: records[suite]=list(csv.DictReader(f))

labels=['Rigid','Fixed active','Variable material','Coordinated']
x=np.arange(len(SUITES));width=.19
fig,ax=plt.subplots(figsize=(10,5.2))
for i,mode in enumerate(MODES):
    vals=[np.mean([float(r['mean_rms_cabin_ms2']) for r in records[s] if r['mode']==mode]) for s in SUITES]
    ax.bar(x+(i-1.5)*width,vals,width,label=labels[i])
ax.set_xticks(x,list(map(str.title,SUITES)))
ax.set_ylabel('Mean RMS cabin acceleration (m/s²)')
ax.set_title('V5 synthetic gust experiment — lower is better')
ax.grid(axis='y',alpha=.25);ax.legend(ncol=2);fig.tight_layout()
fig.savefig(HERE/'v5_acceleration.png',dpi=150);plt.close(fig)

fig,ax=plt.subplots(figsize=(10,5.2))
for i,mode in enumerate(MODES):
    vals=[sum(int(r['cabin_overtravel']) for r in records[s] if r['mode']==mode) for s in SUITES]
    ax.bar(x+(i-1.5)*width,vals,width,label=labels[i])
ax.set_xticks(x,list(map(str.title,SUITES)))
ax.set_ylabel('Cabin > 12 cm (out of 200)')
ax.set_title('V5 synthetic travel-limit violations (zero is the goal)')
ax.grid(axis='y',alpha=.25);ax.legend(ncol=2);fig.tight_layout()
fig.savefig(HERE/'v5_travel_failures.png',dpi=150);plt.close(fig)

w=wind_scenario(9107,'unseen')
traces={m:simulate(w,m,Model(),trace=True)[1] for m in MODES}
fig,axs=plt.subplots(4,1,figsize=(11,11),sharex=True)
for label,mode in zip(labels,MODES):
    dat=traces[mode]
    axs[0].plot(dat['t_s'],dat['cabin_acc_ms2'],label=label,lw=1.1)
    axs[1].plot(dat['t_s'],dat['cabin_rel_m'],label=label,lw=1.1)
for limit in [-.12,.12]:axs[1].axhline(limit,ls='--',lw=.8)
for mode in ('variable_stiffness','coordinated_variable'):
    dat=traces[mode]
    axs[2].plot(dat['t_s'],np.array(dat['k_left_Npm'])/1e6,label=mode+' left',lw=1.2)
    axs[2].plot(dat['t_s'],np.array(dat['k_right_Npm'])/1e6,label=mode+' right',ls='--',lw=.9)
for mode in ('fixed_active','variable_stiffness','coordinated_variable'):
    dat=traces[mode]
    axs[3].plot(dat['t_s'],np.array(dat['stop_force_N'])/1e3,label=mode,lw=1.2)
axs[0].set_ylabel('Cabin accel. m/s²');axs[1].set_ylabel('Relative travel m')
axs[2].set_ylabel('Wing stiffness MN/m');axs[3].set_ylabel('Contact force kN')
axs[3].set_xlabel('Time (s)')
for ax in axs:
    ax.grid(alpha=.22);ax.legend(loc='upper right',fontsize=8,ncol=2)
fig.suptitle('V5 held-out synthetic gust — NOT real flight data')
fig.tight_layout();fig.savefig(HERE/'v5_one_gust_trace.png',dpi=150);plt.close(fig)
print('Created: v5_acceleration.png, v5_travel_failures.png, v5_one_gust_trace.png')

#!/usr/bin/env python3
"""Plot summary and a selected time history of V4 dimensional toy-model results."""
import csv
from pathlib import Path
import numpy as np
import matplotlib.pyplot as plt
from passive_active_v4 import MODES, Model, gust_series, simulate
HERE=Path(__file__).resolve().parent
SUITES=('unseen','stress','delay','failure')
ROWS={}
for suite in SUITES:
    with (HERE/f'results_{suite}.csv').open() as f:
        ROWS[suite]=list(csv.DictReader(f))
labels={'rigid_reference':'Rigid reference','active_only':'Active only','passive_only':'Passive only','hybrid':'Hybrid'}

fig,ax=plt.subplots(figsize=(11,5.4))
xx=np.arange(len(SUITES));width=.2
for j,mode in enumerate(MODES):
    vals=[]
    for s in SUITES:
        vals.append(np.mean([float(r['rms_cabin_acc_ms2']) for r in ROWS[s] if r['mode']==mode]))
    ax.bar(xx+(j-1.5)*width,vals,width,label=labels[mode])
ax.set_xticks(xx,labels=[s.capitalize() for s in SUITES]);ax.set_ylabel('Mean cabin RMS acceleration (m/s²)')
ax.set_title('Synthetic V4 comparison — lower acceleration is better')
ax.legend(ncol=2,fontsize=9);ax.grid(axis='y',alpha=.3)
fig.tight_layout();fig.savefig(HERE/'v4_rms_summary.png',dpi=170);plt.close(fig)

fig,ax=plt.subplots(figsize=(11,5.4))
for j,mode in enumerate(MODES):
    vals=[]
    for s in SUITES:
        vals.append(sum(int(r['cabin_travel_failure']) for r in ROWS[s] if r['mode']==mode))
    ax.bar(xx+(j-1.5)*width,vals,width,label=labels[mode])
ax.set_xticks(xx,labels=[s.capitalize() for s in SUITES]);ax.set_ylabel('Scenarios over 12 cm cabin travel (of 200)')
ax.set_title('Synthetic V4 constraint violations — zero is the goal')
ax.legend(ncol=2,fontsize=9);ax.grid(axis='y',alpha=.3)
fig.tight_layout();fig.savefig(HERE/'v4_travel_failures.png',dpi=170);plt.close(fig)

# Paired held-out gust data for illustrative trace.
w=gust_series(9003,'unseen',Model())
fig,axes=plt.subplots(3,1,figsize=(11,8),sharex=True)
for mode in MODES:
    _,tr=simulate(w,mode,trace=True)
    axes[0].plot(tr['time_s'],tr['cabin_acc_ms2'],label=labels[mode],alpha=.85,lw=1.2)
    axes[1].plot(tr['time_s'],tr['cabin_relative_m'],label=labels[mode],alpha=.85,lw=1.2)
    if mode in ('passive_only','hybrid'):
        axes[2].plot(tr['time_s'],tr['wing_relative_m'],label=labels[mode],alpha=.85,lw=1.2)
axes[0].set_ylabel('Cabin acceleration (m/s²)');axes[1].set_ylabel('Cabin relative z (m)')
axes[2].set_ylabel('Wing/frame flex (m)');axes[2].set_xlabel('Time (s)')
for a in axes: a.grid(alpha=.3);a.legend(fontsize=7,loc='upper right')
axes[1].axhline(.12,ls='--',lw=.8);axes[1].axhline(-.12,ls='--',lw=.8)
axes[2].axhline(.25,ls='--',lw=.8);axes[2].axhline(-.25,ls='--',lw=.8)
fig.suptitle('One held-out synthetic gust history — not measured flight data')
fig.tight_layout();fig.savefig(HERE/'v4_one_gust_trace.png',dpi=170);plt.close(fig)
print('Created: v4_rms_summary.png, v4_travel_failures.png, v4_one_gust_trace.png')

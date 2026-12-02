#!/usr/bin/env python3
"""Generate V3 diagrams from simulation CSVs; does not change model results."""
from pathlib import Path
import csv
from collections import defaultdict
import numpy as np
import matplotlib.pyplot as plt

try:
    from coupled_aircraft_v3 import MODES, DT, Parameters, simulate, v2_disturbance
except ImportError:
    from .coupled_aircraft_v3 import MODES, DT, Parameters, simulate, v2_disturbance
ROOT=Path(__file__).resolve().parent
LABELS=['Rigid','Morphing only','Isolation only','Coordinated V3']

def read_suite(name):
    path=ROOT/f'results_{name}.csv'
    if not path.exists():
        raise SystemExit(f'Missing {path.name}. Run: python3 coupled_v3/coupled_aircraft_v3.py --suite {name}')
    with path.open(newline='') as f:
        return list(csv.DictReader(f))

def grouped(rows):
    g=defaultdict(list)
    for r in rows: g[r['mode']].append(r)
    return g

def main():
    nominal=grouped(read_suite('nominal'))
    fig,axes=plt.subplots(1,3,figsize=(14,4.2))
    x=np.arange(4)
    rms=[np.mean([float(z['rms_cabin_acc_ms2']) for z in nominal[m]]) for m in MODES]
    peak=[np.percentile([float(z['peak_abs_cabin_acc_ms2']) for z in nominal[m]],95) for m in MODES]
    travel=[max(float(z['maximum_relative_travel_m']) for z in nominal[m])*100 for m in MODES]
    for ax,data,title,ylabel in zip(axes,[rms,peak,travel],['Mean cabin RMS','95th-percentile peak','Worst relative cabin travel'],['m/s²','m/s²','cm']):
        ax.bar(x,data)
        ax.set_title(title);ax.set_ylabel(ylabel)
        ax.set_xticks(x,LABELS,rotation=25,ha='right')
        ax.grid(axis='y',alpha=.25)
    axes[2].axhline(12,ls='--',lw=1.5,label='12 cm trial limit');axes[2].legend(fontsize=8)
    fig.suptitle('V3 nominal tests (200 synthetic scenarios; assumed physics)',fontsize=13)
    fig.tight_layout()
    fig.savefig(ROOT/'v3_nominal_comparison.png',dpi=165)
    plt.close(fig)

    suites=['nominal','stress','failure','delay']
    fig,axes=plt.subplots(1,2,figsize=(13,4.7))
    for suite in suites:
        g=grouped(read_suite(suite))
        axes[0].plot(x,[np.mean([float(z['rms_cabin_acc_ms2']) for z in g[m]]) for m in MODES],marker='o',label=suite)
        axes[1].plot(x,[sum(int(z['travel_limit_violated']) for z in g[m]) for m in MODES],marker='o',label=suite)
    axes[0].set_title('Mean cabin RMS by suite');axes[0].set_ylabel('m/s²')
    axes[1].set_title('Travel violations by suite');axes[1].set_ylabel('Number of 200 scenarios')
    for ax in axes:
        ax.set_xticks(x,LABELS,rotation=25,ha='right');ax.grid(alpha=.25);ax.legend(fontsize=8)
    fig.suptitle('Strengths and weaknesses of the coupled-controller assumption',fontsize=13)
    fig.tight_layout();fig.savefig(ROOT/'v3_robustness.png',dpi=165);plt.close(fig)

    gust=v2_disturbance(1017)
    fig,axes=plt.subplots(3,1,figsize=(12,8),sharex=True)
    for mode in MODES:
        _,trace=simulate(gust,mode,return_trace=True)
        axes[0].plot(trace['time_s'],trace['cabin_acc_ms2'],label=mode,alpha=.85,lw=1)
        axes[1].plot(trace['time_s'],trace['cabin_relative_m']*100,label=mode,alpha=.85,lw=1)
        if mode=='coordinated':
            axes[2].plot(trace['time_s'],trace['morph_equiv_ms2'],label='Shell response (accel-equivalent)')
            axes[2].plot(trace['time_s'],trace['suspension_u_ms2'],label='Cabin actuator accel-equivalent',alpha=.85)
    axes[0].set_ylabel('Cabin acceleration (m/s²)');axes[0].legend(ncol=2,fontsize=8)
    axes[1].set_ylabel('Cabin relative travel (cm)')
    axes[1].axhline(12,ls='--'); axes[1].axhline(-12,ls='--')
    axes[2].set_ylabel('Control equivalent (m/s²)');axes[2].set_xlabel('Time (s)');axes[2].legend(fontsize=9)
    for ax in axes: ax.grid(alpha=.25)
    fig.suptitle('One representative seed (1017) — illustrative controls, not morphing geometry',fontsize=12)
    fig.tight_layout();fig.savefig(ROOT/'v3_trace.png',dpi=165);plt.close(fig)
    print('Saved: v3_nominal_comparison.png, v3_robustness.png, v3_trace.png')

if __name__=='__main__':main()

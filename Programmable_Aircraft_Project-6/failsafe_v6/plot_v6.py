#!/usr/bin/env python3
"""Create reproducible V6 illustrative comparison charts from the CSV files."""
from pathlib import Path
import csv
import numpy as np
import matplotlib.pyplot as plt
from dataclasses import replace
from failsafe_v6 import HERE, Model, V6Stops, wind_scenario, batch_simulate_v6

SUITES=['unseen','stress','delay','failure']
MODES=['fixed_active','coordinated_v5','v6_fail_safe']
LABELS=['Fixed active (V5)','Coordinated (V5)','V6 default']
def read(suite):
    path=HERE/f'results_{suite}.csv'
    if not path.exists():raise FileNotFoundError(f'Run failsafe_v6.py --suite {suite} first')
    with path.open() as f:return list(csv.DictReader(f))

rows={s:read(s) for s in SUITES}
tuned=list(csv.DictReader((HERE/'v6_tuned_holdout.csv').open()))
for metric,title,outfile,unit in [
 ('mean_rms_cabin_ms2','Cabin RMS acceleration — synthetic V6','v6_mean_acceleration.png','m/s²'),
 ('cabin_overtravel','Scenarios exceeding 12 cm — synthetic V6','v6_overtravel.png','Scenarios / 200'),
 ('peak_cabin_ms2','95th-percentile peak acceleration — synthetic V6','v6_p95_peak.png','m/s²')]:
    fig,ax=plt.subplots(figsize=(11,5.5))
    xx=np.arange(len(SUITES)); width=.18
    for n,m in enumerate(MODES+['v6_tuned']):
        vals=[]
        for s in SUITES:
            if m=='v6_tuned':
                row=next(r for r in tuned if r['suite']==s and r['design']=='v6_tuned')
                v=float(row['travel_fails'] if metric=='cabin_overtravel' else row['mean_rms_ms2'] if metric=='mean_rms_cabin_ms2' else row['p95_peak_ms2'])
            else:
                sub=[r for r in rows[s] if r['mode']==m]
                nums=np.array([float(r[metric]) for r in sub])
                v=float(nums.sum() if metric=='cabin_overtravel' else np.mean(nums) if metric=='mean_rms_cabin_ms2' else np.percentile(nums,95))
            vals.append(v)
        ax.bar(xx+(n-1.5)*width,vals,width,label=(LABELS+['V6 tuned'])[n])
    ax.set_xticks(xx,SUITES);ax.set_ylabel(unit);ax.set_title(title);ax.grid(axis='y',alpha=.22)
    ax.legend(fontsize=8);fig.tight_layout();fig.savefig(HERE/outfile,dpi=170);plt.close(fig)

fig,ax=plt.subplots(figsize=(11,5.5));xx=np.arange(len(SUITES));width=.22
for n,m in enumerate(['coordinated_v5','v6_fail_safe','v6_tuned']):
    vals=[]
    for s in SUITES:
        if m=='v6_tuned':
            vals.append(float(next(r for r in tuned if r['suite']==s and r['design']==m)['p95_stop_force_kN']))
        else:
            sub=[r for r in rows[s] if r['mode']==m]
            vals.append(float(np.percentile([float(r.get('peak_restraint_force_N') or r.get('peak_stop_force_N'))/1000 for r in sub],95)))
    ax.bar(xx+(n-1)*width,vals,width,label={'coordinated_v5':'V5 stop','v6_fail_safe':'V6 default restraint','v6_tuned':'V6 tuned restraint'}[m])
ax.set_xticks(xx,SUITES);ax.set_ylabel('P95 peak restraint force (kN)');ax.grid(axis='y',alpha=.2)
ax.set_title('Contact/restraint-force trade-off — hypothetical material law')
ax.legend(fontsize=8);fig.tight_layout();fig.savefig(HERE/'v6_restraint_force.png',dpi=170);plt.close(fig)

# One independent, illustrative time history (not worst case)
wind=wind_scenario(39112,'failure')[None,:,:]
p=replace(Model(),fail_active_at_s=10.)
r,trace=batch_simulate_v6(wind,'v6_fail_safe',p=p,trace_index=0)
t=np.array(trace['t_s'])
fig,axes=plt.subplots(3,1,figsize=(11,8),sharex=True)
axes[0].plot(t,trace['cabin_acc_ms2']);axes[0].set_ylabel('Cabin acceleration (m/s²)')
axes[1].plot(t,np.array(trace['cabin_travel_m'])*100)
axes[1].axhline(12,ls='--',lw=1);axes[1].axhline(-12,ls='--',lw=1);axes[1].set_ylabel('Cabin travel (cm)')
axes[2].plot(t,np.array(trace['soft_force_N'])/1000,label='Soft restraint')
axes[2].plot(t,np.array(trace['hard_force_N'])/1000,label='Hard restraint')
axes[2].set_ylabel('Restraining force (kN)');axes[2].set_xlabel('Time (s)');axes[2].legend()
for ax in axes:ax.axvline(10,ls=':',lw=1);ax.grid(alpha=.15)
fig.suptitle('V6 example: active systems fail at 10 seconds (synthetic)')
fig.tight_layout();fig.savefig(HERE/'v6_failure_trace.png',dpi=170);plt.close(fig)
print('Saved 5 V6 figures to',HERE)

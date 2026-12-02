#!/usr/bin/env python3
"""V6 hypothetical, vertical-only fail-safe passenger capsule with compliant stops.

Compares exactly paired V5-style synthetic gusts. A two-panel wing/structural frame
moves relative to a suspended cabin. No claim of real-world aircraft dynamics.
"""
from __future__ import annotations
import argparse
from dataclasses import dataclass, replace
import csv
from pathlib import Path
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/'programmable_v5'))
from programmable_v5 import Model, DT, N, SEED_START, SUITES, wind_scenario
from batch_v5 import batch_simulate

MODES=('rigid_reference','fixed_active','coordinated_v5','progressive_stops','v6_fail_safe')

@dataclass(frozen=True)
class V6Stops:
    # Unilateral deformable cushions engage BEFORE the trial travel limit.
    # These are illustrative force laws and NOT validated aircraft hardware.
    soft_start_m:float=.070
    hard_start_m:float=.110
    travel_trial_limit_m:float=.12
    soft_k_Npm:float=900000.0
    soft_c_Nspm:float=43000.0
    hard_k_Npm:float=3200000.0
    hard_c_Nspm:float=95000.0
    # Approach velocity increases passive dissipative force; no active power needed.
    soft_ramp_m:float=.025
    # Early active displacement guard for v6 only
    guard_start_m:float=.048
    guard_gain_per_s2:float=155.0
    guard_preview_s:float=.16


def validate(s:V6Stops, p:Model)->None:
    if not (0<s.soft_start_m<s.hard_start_m<s.travel_trial_limit_m):
        raise ValueError('contact thresholds must increase and be below 12 cm trial limit')
    if s.soft_ramp_m<=0:raise ValueError('ramp must be positive')
    if min(s.soft_k_Npm,s.soft_c_Nspm,s.hard_k_Npm,s.hard_c_Nspm)<0:
        raise ValueError('stiffness and damping cannot be negative')
    if p.cabin_travel_limit_m!=s.travel_trial_limit_m:raise ValueError('travel limits must agree')


def passive_force(z:np.ndarray,zdot:np.ndarray,s:V6Stops):
    """Signed unilateral force F opposing displacement, positive dissipation only.

    Smooth soft zone; force and damping have continuous onset at first contact.
    Hard zone adds a second stiffness/damping region. A stop is NOT a constraint:
    bodies may still pass the specified trial 12 cm boundary.
    """
    distance=np.abs(z)
    direction=np.sign(z)
    outward=np.maximum(0, direction*zdot)
    soft=np.maximum(distance-s.soft_start_m,0.)
    hard=np.maximum(distance-s.hard_start_m,0.)
    # Smooth polynomial onset ~x^2 before becoming approximately linear.
    soft_deflection=soft*soft/(soft+s.soft_ramp_m)
    soft_blend=soft/(soft+s.soft_ramp_m+1e-15)
    hard_deflection=hard*hard/(hard+.010)
    hard_blend=hard/(hard+.010+1e-15)
    Fsoft=s.soft_k_Npm*soft_deflection+s.soft_c_Nspm*outward*soft_blend
    Fhard=s.hard_k_Npm*hard_deflection+s.hard_c_Nspm*outward*hard_blend
    # Opposes outward movement: force*zdot <=0 while dissipative component is active
    return -direction*(Fsoft+Fhard),Fsoft,Fhard


def batch_simulate_v6(winds:np.ndarray,mode:str,p:Model=Model(),s:V6Stops=V6Stops(),trace_index:int|None=None):
    if mode not in MODES:raise ValueError('unsupported mode')
    validate(s,p)
    if winds.ndim!=3 or winds.shape[1:]!=(N,2) or not np.isfinite(winds).all():
        raise ValueError('winds must be finite (scenarios,N,2)')
    if mode in ('rigid_reference','fixed_active','coordinated_v5') and trace_index is None:
        v5mode={'coordinated_v5':'coordinated_variable'}.get(mode,mode)
        out=batch_simulate(winds,v5mode,p)
        for row in out: row['mode']=mode
        return out
    ns=winds.shape[0]
    rigid=(mode=='rigid_reference');variable=mode not in ('rigid_reference','fixed_active')
    coordinated=mode not in ('rigid_reference','fixed_active')
    progressive=mode in ('progressive_stops','v6_fail_safe')
    guarded=mode=='v6_fail_safe'
    mf=p.mass_frame_kg+(p.mass_cabin_kg if rigid else 0.)
    mu=p.mass_panel_kg*mf/(p.mass_panel_kg+mf)
    r=np.zeros((ns,2));rdot=np.zeros((ns,2));vframe=np.zeros(ns)
    z=np.zeros(ns);zdot=np.zeros(ns);lift=np.zeros((ns,2));cabin_u=np.zeros(ns)
    k=np.full((ns,2),p.variable_k_rest_Npm if variable else p.baseline_panel_k_Npm)
    zeta=np.full((ns,2),p.variable_zeta_min if variable else p.baseline_panel_zeta)
    cz=np.full(ns,p.cabin_damping_ratio)
    wc=2*np.pi*p.cabin_frequency_Hz;kc=p.mass_cabin_kg*wc*wc
    nd=max(1,round((p.variable_sense_delay_s+p.extra_delay_s)/DT))
    maxz=np.zeros(ns);maxr=np.zeros(ns);maxa=np.zeros(ns);maxstop=np.zeros(ns)
    maxsoft=np.zeros(ns);maxhard=np.zeros(ns);max_spring=np.zeros(ns)
    maxlift=np.zeros(ns);maxu=np.zeros(ns)
    suma2=np.zeros(ns);sumf2=np.zeros(ns);sum_energy=np.zeros(ns);absorbed=np.zeros(ns)
    collisions=np.zeros(ns,dtype=int);was_contact=np.zeros(ns,dtype=bool)
    hard_collisions=np.zeros(ns,dtype=int);was_hard=np.zeros(ns,dtype=bool)
    contact_duration=np.zeros(ns)
    trace={} if trace_index is not None else None
    if trace is not None:
        trace={key:[] for key in ('t_s','wind_left_ms','wind_right_ms','cabin_acc_ms2','frame_acc_ms2',
              'cabin_travel_m','soft_force_N','hard_force_N','cabin_actuator_N','left_panel_m','right_panel_m')}
    for i in range(N):
        now=i*DT
        measured=winds[:,i-nd,:] if i>=nd else np.zeros((ns,2))
        enabled=p.fail_active_at_s is None or now<p.fail_active_at_s
        if variable and enabled:
            demand=np.minimum(1.,np.maximum(np.abs(r)/.095,np.abs(measured)/2.8))
            wk=p.variable_k_rest_Npm+(p.variable_k_max_Npm-p.variable_k_rest_Npm)*demand
            wz=p.variable_zeta_min+(p.variable_zeta_max-p.variable_zeta_min)*np.minimum(1.,np.abs(rdot)+np.abs(measured)/3.)
            dk=np.clip((wk-k)*DT/p.variable_k_tau_s,-p.variable_k_ramp_Npmps*DT,p.variable_k_ramp_Npmps*DT)
            k=np.clip(k+dk,p.variable_k_min_Npm,p.variable_k_max_Npm)
            zeta+=DT/p.variable_zeta_tau_s*(wz-zeta)
        wanted=(-p.lift_fraction*p.aero_gain_N_per_ms_each*measured if mode!='rigid_reference' and enabled else 0.)
        wanted=np.clip(wanted,-p.lift_limit_N_each,p.lift_limit_N_each)
        lift=np.clip(lift+np.clip((wanted-lift)*DT/max(DT,p.lift_tau_s),-p.lift_slew_Nps_each*DT,p.lift_slew_Nps_each*DT),-p.lift_limit_N_each,p.lift_limit_N_each)
        damp=2*zeta*np.sqrt(k*mu)
        spring=k*r+damp*rdot
        aero=p.aero_gain_N_per_ms_each*(winds[:,i,:]-(vframe[:,None]+rdot))+lift
        if rigid:
            stop=np.zeros(ns);soft=np.zeros(ns);hard=np.zeros(ns);cabin_u[:]=0.;force=np.zeros(ns)
        else:
            if coordinated and enabled:
                anticipated=z+.12*zdot
                cz_target=p.cabin_zeta_low+(p.cabin_zeta_high-p.cabin_zeta_low)*np.clip((np.abs(anticipated)-.04)/.06,0,1)
                cz+=DT/p.cabin_zeta_tau_s*(cz_target-cz)
            elif not coordinated: cz[:]=p.cabin_damping_ratio
            cc=2*cz*p.mass_cabin_kg*wc
            future=z+(s.guard_preview_s if guarded else .12)*zdot
            threshold=s.guard_start_m if guarded else p.cabin_guard_m
            guard_gain=s.guard_gain_per_s2 if guarded else p.cabin_guard_gain_per_s2
            guard=-np.sign(future)*guard_gain*np.maximum(0.,np.abs(future)-threshold)
            aim=p.mass_cabin_kg*(-p.cabin_skyhook_per_s*(vframe+zdot)+guard) if enabled else np.zeros(ns)
            aim=np.clip(aim,-p.cabin_actuator_limit_N,p.cabin_actuator_limit_N)
            cabin_u=np.clip(cabin_u+np.clip((aim-cabin_u)*DT/max(DT,p.cabin_actuator_tau_s),-p.cabin_actuator_slew_Nps*DT,p.cabin_actuator_slew_Nps*DT),-p.cabin_actuator_limit_N,p.cabin_actuator_limit_N)
            if progressive:
                stop,soft,hard=passive_force(z,zdot,s)
                contact=np.abs(z)>s.soft_start_m
                hard_contact=np.abs(z)>s.hard_start_m
            else:
                penetration=np.maximum(0.,np.abs(z)-p.cabin_travel_limit_m)
                outward=np.maximum(0.,np.sign(z)*zdot)
                stop=-np.sign(z)*(p.stop_stiffness_Npm*penetration+np.where(penetration>0,p.stop_damping_Nspm*outward,0.))
                soft=np.abs(stop);hard=np.zeros(ns)
                contact=penetration>0
                hard_contact=np.zeros(ns,dtype=bool)
            collisions+=contact & ~was_contact;was_contact=contact
            hard_collisions+=hard_contact & ~was_hard;was_hard=hard_contact
            contact_duration+=contact*DT
            # work by viscous contacts (always nonnegative during outward motion)
            absorbed+=np.maximum(0.,-stop*zdot)*DT
            force=-kc*z-cc*zdot+cabin_u+stop
        aframe=(spring.sum(axis=1)-force)/mf
        awing=(aero-spring)/p.mass_panel_kg
        if rigid: acab=aframe
        else:
            acab=force/p.mass_cabin_kg
            zdot+=(acab-aframe)*DT;z+=zdot*DT
        rdot+=(awing-aframe[:,None])*DT;r+=rdot*DT
        vframe+=aframe*DT
        maxz=np.maximum(maxz,np.abs(z));maxr=np.maximum(maxr,np.max(np.abs(r),axis=1))
        maxa=np.maximum(maxa,np.abs(acab));maxstop=np.maximum(maxstop,np.abs(stop))
        maxsoft=np.maximum(maxsoft,soft);maxhard=np.maximum(maxhard,hard)
        max_spring=np.maximum(max_spring,np.max(np.abs(spring),axis=1))
        maxlift=np.maximum(maxlift,np.max(np.abs(lift),axis=1))
        maxu=np.maximum(maxu,np.abs(cabin_u))
        suma2+=acab**2;sumf2+=aframe**2
        sum_energy+=(np.abs(cabin_u*zdot)+np.sum(np.abs(lift*(vframe[:,None]+rdot)),axis=1))*DT
        if trace is not None and i%4==0:
            j=trace_index
            vals=(now,winds[j,i,0],winds[j,i,1],acab[j],aframe[j],z[j],soft[j],hard[j],cabin_u[j],r[j,0],r[j,1])
            for key,val in zip(trace,vals):trace[key].append(float(val))
    rows=[]
    for j in range(ns):
        rows.append(dict(mode=mode,mean_rms_cabin_ms2=float(np.sqrt(suma2[j]/N)),peak_cabin_ms2=float(maxa[j]),
        mean_rms_frame_ms2=float(np.sqrt(sumf2[j]/N)),max_cabin_travel_m=float(maxz[j]),
        cabin_overtravel=int(maxz[j]>s.travel_trial_limit_m),
        cabin_soft_contact_events=int(collisions[j]),cabin_hard_contact_events=int(hard_collisions[j]),
        peak_restraint_force_N=float(maxstop[j]),peak_soft_force_N=float(maxsoft[j]),
        peak_hard_force_N=float(maxhard[j]),contact_duration_s=float(contact_duration[j]),
        passive_work_during_outward_motion_J=float(absorbed[j]),
        max_panel_deflection_m=float(maxr[j]),panel_overtravel=int(maxr[j]>p.panel_deflection_limit_m),
        peak_joint_force_N=float(max_spring[j]),peak_lift_control_N=float(maxlift[j]),peak_cabin_control_N=float(maxu[j]),
        abs_active_work_proxy_J=float(sum_energy[j])))
    return (rows,trace) if trace is not None else rows


def run_suite(suite='unseen',scenarios=200,s:V6Stops=V6Stops(),p:Model=Model()):
    if suite not in SUITES:raise ValueError('unknown suite')
    if scenarios<1: raise ValueError('scenarios must be positive')
    if suite=='delay':p=replace(p,extra_delay_s=.20)
    if suite=='failure':p=replace(p,fail_active_at_s=10.)
    seeds=list(range(SEED_START[suite],SEED_START[suite]+scenarios))
    winds=np.stack([wind_scenario(seed,suite) for seed in seeds])
    by_mode={m:batch_simulate_v6(winds,m,p,s) for m in MODES}
    out=[]
    for j,seed in enumerate(seeds):
        for m in MODES:
            row=by_mode[m][j];row.update(suite=suite,seed=seed)
            out.append(row)
    return out


def report(rows):
    suite=rows[0]['suite']; n=len(rows)//len(MODES)
    print(f'V6 synthetic 1D fail-safe research model | suite={suite} | scenarios={n}')
    print('MODE               mean RMS  P95 peak  max travel  >12cm cases  P95 stop kN  P95 peak m/s2')
    for mode in MODES:
        r=[x for x in rows if x['mode']==mode]
        pk=np.percentile([x['peak_cabin_ms2'] for x in r],95)
        st=np.percentile([x.get('peak_restraint_force_N',x.get('peak_stop_force_N',0)) for x in r],95)/1000
        print(f'{mode:20s} {np.mean([x["mean_rms_cabin_ms2"] for x in r]):7.4f}  {pk:8.3f} '
              f'{max(x["max_cabin_travel_m"] for x in r):10.3f}  {sum(x["cabin_overtravel"] for x in r):3d}/{n:3d}'
              f'       {st:9.2f}       {pk:8.3f}')
    print('CAUTION: hypothetical forces/materials; NOT CFD/FEM/6DOF, flight safety, certification or actual material testing.')


def save(rows,path):
    with path.open('w',newline='') as f:
        keys=list(dict.fromkeys(k for row in rows for k in row))
        writer=csv.DictWriter(f,fieldnames=keys);writer.writeheader();writer.writerows(rows)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--suite',choices=SUITES,default='unseen')
    ap.add_argument('--scenarios',type=int,default=200)
    ap.add_argument('--output',type=Path)
    a=ap.parse_args();rows=run_suite(a.suite,a.scenarios);report(rows)
    out=a.output or HERE/f'results_{a.suite}.csv';save(rows,out);print('Saved:',out)

if __name__=='__main__':main()

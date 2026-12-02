#!/usr/bin/env python3
"""V5: reduced-order TWO-panel programmable-impedance shell/frame/cabin simulation.

A deterministic research toy model, not CFD, a 6-DOF aircraft, a trained AI model,
validated material physics or safety evidence.  All parameters are illustrative.

Two independent left/right wing panel relative vertical motions are connected to a
single vertical fuselage/frame degree of freedom. A passenger capsule is suspended
from the frame. The model has NO roll/pitch dynamics or actual airfoil shape changes.
"""
from __future__ import annotations
import argparse
import csv
from collections import deque
from dataclasses import dataclass, replace
from pathlib import Path
from statistics import mean
import numpy as np

HERE=Path(__file__).resolve().parent
DT=0.005
DURATION=20.0
N=int(round(DURATION/DT))
MODES=('rigid_reference','fixed_active','variable_stiffness','coordinated_variable')
SUITES=('train','unseen','stress','delay','failure')
SEED_START={'train':1100,'unseen':9100,'stress':19100,'delay':29100,'failure':39100}

@dataclass(frozen=True)
class Model:
    mass_panel_kg: float=6000.0
    mass_frame_kg: float=55000.0
    mass_cabin_kg: float=18000.0
    aero_gain_N_per_ms_each: float=95000.0
    # These are velocity-relative gust forces, NOT a real lift coefficient.
    baseline_panel_k_Npm: float=48e6
    baseline_panel_zeta: float=.35
    variable_k_min_Npm: float=2.5e6
    variable_k_max_Npm: float=16e6
    variable_k_rest_Npm: float=5e6
    variable_zeta_min: float=.28
    variable_zeta_max: float=.95
    variable_k_ramp_Npmps: float=48e6
    variable_k_tau_s: float=.11
    variable_zeta_tau_s: float=.13
    variable_sense_delay_s: float=.045
    lift_fraction: float=.65
    lift_limit_N_each: float=67500.0
    lift_slew_Nps_each: float=390000.0
    lift_tau_s: float=.085
    extra_delay_s: float=0.0
    fail_active_at_s: float | None=None
    panel_deflection_limit_m: float=.25
    cabin_frequency_Hz: float=.72
    cabin_damping_ratio: float=.35
    cabin_zeta_low: float=.22
    cabin_zeta_high: float=.80
    cabin_zeta_tau_s: float=.10
    cabin_travel_limit_m: float=.12
    cabin_guard_m: float=.060
    cabin_skyhook_per_s: float=2.5
    cabin_guard_gain_per_s2: float=110.0
    cabin_actuator_limit_N: float=24000.0
    cabin_actuator_slew_Nps: float=420000.0
    cabin_actuator_tau_s: float=.065
    # Nonlinear contact-force approximation (not validated crash stops).
    stop_stiffness_Npm: float=2.0e6
    stop_damping_Nspm: float=65000.0


def wind_scenario(seed:int,suite:str)->np.ndarray:
    """Generate paired, correlated left/right synthetic vertical gust velocity (m/s)."""
    if suite not in SUITES: raise ValueError('unknown suite')
    rng=np.random.default_rng(seed)
    t=np.arange(N)*DT
    common=np.zeros(N); differential=np.zeros(N)
    for _ in range(9):
        center=rng.uniform(.7,DURATION-.7)
        width=rng.uniform(.10,.67)
        amp=rng.uniform(.20,2.1)*rng.choice([-1.,1.])
        pulse=np.exp(-.5*((t-center)/width)**2)
        common+=amp*pulse
        differential+=rng.uniform(-.30,.30)*abs(amp)*pulse
    if suite!='train':
        c=rng.uniform(2.,DURATION-4)
        width=rng.uniform(.4,1.8)
        amp=rng.uniform(.3,1.5)*rng.choice([-1.,1.])
        common+=.5*amp*(np.tanh((t-c)/.13)-np.tanh((t-c-width)/.13))
        differential+=.18*np.sin(2*np.pi*(.6*t+.05*t*t)+rng.uniform(0,6.28))
    if suite=='stress':
        common*=1.35;differential*=1.35
    return np.stack((common+differential,common-differential),axis=1)


def bounded_actuator(previous:float,target:float,tau:float,slew:float,limit:float)->float:
    target=max(-limit,min(limit,target))
    change=max(-slew*DT,min(slew*DT,(target-previous)*DT/max(DT,tau)))
    return max(-limit,min(limit,previous+change))


def simulate(wind:np.ndarray,mode:str,p:Model=Model(),trace:bool=False)->dict | tuple[dict,dict]:
    if mode not in MODES:raise ValueError('unknown mode')
    if wind.shape!=(N,2) or not np.isfinite(wind).all():raise ValueError('wind must be finite Nx2 array')
    rigid=mode=='rigid_reference'
    material=mode in ('variable_stiffness','coordinated_variable')
    lift_active=mode in ('fixed_active','coordinated_variable')
    adaptive_cabin=mode=='coordinated_variable'
    mass_frame=p.mass_frame_kg+(p.mass_cabin_kg if rigid else 0.)
    mu=p.mass_panel_kg*mass_frame/(p.mass_panel_kg+mass_frame)
    r=np.zeros(2);rdot=np.zeros(2);vframe=0.
    z=zdot=0.; lift_u=np.zeros(2);cabin_u=0.
    k=np.full(2,p.variable_k_rest_Npm if material else p.baseline_panel_k_Npm)
    zeta=np.full(2,p.variable_zeta_min if material else p.baseline_panel_zeta)
    cabin_zeta=p.cabin_damping_ratio
    wc=2*np.pi*p.cabin_frequency_Hz
    kc=p.mass_cabin_kg*wc*wc
    delay_steps=max(1,int(round((p.variable_sense_delay_s+p.extra_delay_s)/DT)))
    history=deque([np.zeros(2) for _ in range(delay_steps)],maxlen=delay_steps)
    max_z=max_r=max_acc=max_stop=0.;contact_events=0;contacts_active=False
    max_material_force=max_lift=max_cabin_u=0.
    sum_acc2=sum_frame2=0.;material_positive_work=0.;material_dissipated=0.;control_work=0.
    trace_data={'t_s':[],'wind_left_ms':[],'wind_right_ms':[],
                'cabin_acc_ms2':[],'frame_acc_ms2':[],'cabin_rel_m':[],
                'left_deflection_m':[],'right_deflection_m':[],
                'k_left_Npm':[],'k_right_Npm':[],'cabin_zeta':[],
                'stop_force_N':[]} if trace else None
    for i in range(N):
        now=i*DT
        measured=history[0];history.append(wind[i].copy())
        enabled=p.fail_active_at_s is None or now<p.fail_active_at_s
        for j in (0,1):
            # Local material stiffness controller uses locally sensed pressure gust
            # plus measured structural displacement. This is a simple heuristic,
            # not a trained policy or verified MPC.
            if material:
                if enabled:
                    demand=min(1.,max(abs(r[j])/.095,abs(measured[j])/2.8))
                    wanted=p.variable_k_rest_Npm+(p.variable_k_max_Npm-p.variable_k_rest_Npm)*demand
                    wanted_zeta=p.variable_zeta_min+(p.variable_zeta_max-p.variable_zeta_min)*min(1.,abs(rdot[j])/1.0+abs(measured[j])/3.0)
                else:
                    # A powered-free return-to-rest is NOT assumed. Freeze last
                    # stiffness at failure; material keeps its passive damping.
                    wanted=k[j];wanted_zeta=zeta[j]
                delta=max(-p.variable_k_ramp_Npmps*DT,min(p.variable_k_ramp_Npmps*DT,(wanted-k[j])*DT/p.variable_k_tau_s))
                new_k=float(np.clip(k[j]+delta,p.variable_k_min_Npm,p.variable_k_max_Npm))
                # Positive spring energy injected by increasing stiffness at nonzero strain
                material_positive_work+=max(0.,.5*(new_k-k[j])*r[j]**2)
                k[j]=new_k
                zeta[j]+=DT/p.variable_zeta_tau_s*(wanted_zeta-zeta[j])
            target=-p.lift_fraction*p.aero_gain_N_per_ms_each*measured[j] if lift_active and enabled else 0.
            lift_u[j]=bounded_actuator(lift_u[j],target,p.lift_tau_s,p.lift_slew_Nps_each,p.lift_limit_N_each)
        # The wing/framework/cabin are coupled, not independent prescribed accelerations.
        spring=np.zeros(2);aero=np.zeros(2)
        for j in (0,1):
            damp=2*zeta[j]*np.sqrt(k[j]*mu)
            spring[j]=k[j]*r[j]+damp*rdot[j]
            material_dissipated+=damp*rdot[j]**2*DT
            wing_vel=vframe+rdot[j]
            aero[j]=p.aero_gain_N_per_ms_each*(wind[i,j]-wing_vel)+lift_u[j]
        if rigid:
            cabin_force=0.;stopforce=0.;cabin_u=0.
        else:
            if adaptive_cabin and enabled:
                # Stronger damping near stroke, lighter damping in ordinary motion.
                anticipated=z+.12*zdot
                blend=min(1.,max(0.,(abs(anticipated)-.04)/.06))
                target_zeta=p.cabin_zeta_low+(p.cabin_zeta_high-p.cabin_zeta_low)*blend
                cabin_zeta+=DT/p.cabin_zeta_tau_s*(target_zeta-cabin_zeta)
            elif not adaptive_cabin:
                cabin_zeta=p.cabin_damping_ratio
            # after power failure retain passive suspension. Damping is non-active.
            cc=2*cabin_zeta*p.mass_cabin_kg*wc
            # skyhook + predictive soft travel guard. Actuator current not modeled.
            anticipated=z+.12*zdot
            excess=max(0.,abs(anticipated)-p.cabin_guard_m)
            guard=-np.sign(anticipated)*p.cabin_guard_gain_per_s2*excess
            aim_acc=-p.cabin_skyhook_per_s*(vframe+zdot)+guard if enabled else 0.
            cabin_u=bounded_actuator(cabin_u,aim_acc*p.mass_cabin_kg,
                       p.cabin_actuator_tau_s,p.cabin_actuator_slew_Nps,p.cabin_actuator_limit_N)
            # Idealized unilateral compression stop; engages AFTER the 12 cm trial
            # boundary is exceeded, so limit violations must still be reported.
            penetration=max(0.,abs(z)-p.cabin_travel_limit_m)
            outward_speed=np.sign(z)*zdot
            stopforce= -np.sign(z)*(p.stop_stiffness_Npm*penetration+
                (p.stop_damping_Nspm*max(0.,outward_speed) if penetration>0 else 0.))
            engaged=penetration>0.
            if engaged and not contacts_active:contact_events+=1
            contacts_active=engaged
            cabin_force=-kc*z-cc*zdot+cabin_u+stopforce
        a_frame=(float(spring.sum())-cabin_force)/mass_frame
        wing_acc=(aero-spring)/p.mass_panel_kg
        if rigid:
            a_cab=a_frame;z=zdot=0.
        else:
            a_cab=cabin_force/p.mass_cabin_kg
            zdot+=(a_cab-a_frame)*DT;z+=zdot*DT
        rdot+=(wing_acc-a_frame)*DT;r+=rdot*DT
        vframe+=a_frame*DT
        max_z=max(max_z,abs(z));max_r=max(max_r,float(np.max(np.abs(r))))
        max_stop=max(max_stop,abs(stopforce));max_acc=max(max_acc,abs(a_cab))
        max_material_force=max(max_material_force,float(np.max(np.abs(spring))))
        max_lift=max(max_lift,float(np.max(np.abs(lift_u))))
        max_cabin_u=max(max_cabin_u,abs(cabin_u))
        sum_acc2+=a_cab*a_cab;sum_frame2+=a_frame*a_frame
        # only illustrative mechanical-work proxy: positive work not a battery model
        control_work+=abs(cabin_u*zdot)*DT+float(np.sum(np.abs(lift_u*(vframe+rdot))))*DT
        if trace and i%4==0:
            values=(now,wind[i,0],wind[i,1],a_cab,a_frame,z,r[0],r[1],k[0],k[1],cabin_zeta,stopforce)
            for key,val in zip(trace_data,values):trace_data[key].append(float(val))
    out={'mode':mode,'mean_rms_cabin_ms2':float(np.sqrt(sum_acc2/N)),
         'peak_cabin_ms2':float(max_acc),'mean_rms_frame_ms2':float(np.sqrt(sum_frame2/N)),
         'max_cabin_travel_m':float(max_z),'cabin_overtravel':int(max_z>p.cabin_travel_limit_m),
         'cabin_stop_engagements':contact_events,'peak_stop_force_N':max_stop,
         'max_panel_deflection_m':max_r,'panel_overtravel':int(max_r>p.panel_deflection_limit_m),
         'max_panel_joint_force_N':max_material_force,'max_lift_actuator_N':max_lift,
         'max_cabin_actuator_N':max_cabin_u,
         'material_positive_modulation_work_J':material_positive_work,
         'material_damping_dissipation_J':material_dissipated,
         'absolute_actuator_work_proxy_J':control_work}
    return (out,trace_data) if trace else out


def run_suite(suite='unseen',scenarios=200,p:Model=Model())->list[dict]:
    if suite not in SUITES:raise ValueError('unknown suite')
    if scenarios<1:raise ValueError('scenarios must be >=1')
    if suite=='delay':p=replace(p,extra_delay_s=.20)
    if suite=='failure':p=replace(p,fail_active_at_s=DURATION/2)
    records=[]
    for seed in range(SEED_START[suite],SEED_START[suite]+scenarios):
        wind=wind_scenario(seed,suite)
        for mode in MODES:
            item=simulate(wind,mode,p)
            item.update({'suite':suite,'seed':seed})
            records.append(item)
    return records


def summarize(rows:list[dict])->str:
    suite=rows[0]['suite'];count=len(rows)//len(MODES)
    result=[f'V5 two-panel vertical shell/frame/cabin TOY MODEL | suite={suite} | seeds={count}',
            'mode                   mean RMS    P95 peak   max travel   cabin fails  wing fails  stop cases']
    for mode in MODES:
        a=[x for x in rows if x['mode']==mode]
        result.append(f'{mode:23s} {mean(x["mean_rms_cabin_ms2"] for x in a):8.4f}  '
                      f'{np.percentile([x["peak_cabin_ms2"] for x in a],95):9.3f}   '
                      f'{max(x["max_cabin_travel_m"] for x in a):8.3f}    '
                      f'{sum(x["cabin_overtravel"] for x in a):3d}/{len(a):<3d}      '
                      f'{sum(x["panel_overtravel"] for x in a):3d}/{len(a):<3d}      '
                      f'{sum(x["cabin_stop_engagements"]>0 for x in a):3d}/{len(a):<3d}')
    result.append('All materials, gusts, gains, forces and contacts are hypothetical; not CFD, FEM,')
    result.append('6-DOF, trained AI, physical material testing, or certification evidence.')
    return '\n'.join(result)


def write_csv(rows:list[dict],path:Path)->None:
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',newline='') as f:
        wr=csv.DictWriter(f,fieldnames=list(rows[0]));wr.writeheader();wr.writerows(rows)


def main()->None:
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite',choices=SUITES,default='unseen')
    parser.add_argument('--scenarios',type=int,default=200)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    from batch_v5 import batch_suite
    rows=batch_suite(args.suite,args.scenarios)
    print(summarize(rows))
    path=args.output or HERE/f'results_{args.suite}.csv'
    write_csv(rows,path)
    print('Saved:',path)

if __name__=='__main__':main()

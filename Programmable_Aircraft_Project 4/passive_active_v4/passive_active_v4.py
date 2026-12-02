#!/usr/bin/env python3
"""V4: vertical perturbation two-mass wing/frame + suspended passenger capsule.

NOT CFD, Navier-Stokes solution, a full aircraft, certified aeroelastic model, or trained AI.
The 'passive' response is a spring-damper wing; 'active' commands a bounded incremental
lift force; 'hybrid' combines both. A shared active cabin isolator provides comparison.
Only vertical 1D motion is simulated, with a frame/wing structural degree of freedom.
All parameters are hypothetical; this is a scientific-method software prototype.
"""
from __future__ import annotations
import argparse
from collections import deque
import csv
from dataclasses import dataclass, replace
from pathlib import Path
from statistics import mean
import numpy as np

HERE = Path(__file__).resolve().parent
DT = 0.01
DURATION = 22.0
N = round(DURATION / DT)
MODES = ('rigid_reference', 'active_only', 'passive_only', 'hybrid')
SUITES = ('train', 'unseen', 'stress', 'delay', 'failure')

@dataclass(frozen=True)
class Model:
    # Nominal masses and linear unsteady-lift slope, not a specific aircraft
    mass_wing: float = 12000.0
    mass_frame: float = 55000.0
    mass_cabin: float = 18000.0
    aero_gain_N_per_ms: float = 190000.0
    aero_damping_N_per_ms: float = 23000.0
    stiff_wing_N_per_m: float = 48e6
    stiff_wing_zeta: float = .35
    compliant_wing_N_per_m: float = 1.8e6
    compliant_wing_zeta: float = .48
    wing_motion_limit_m: float = .25
    # Cabin supports, same in three compared modes
    cabin_freq_Hz: float = .72
    cabin_damping_ratio: float = .35
    suspension_limit_m: float = .12
    cabin_actuator_limit_N: float = 24000.0
    cabin_actuator_slew_Nps: float = 420000.0
    cabin_actuator_tau_s: float = .065
    cabin_skyhook_gain_per_s: float = 2.5
    guard_threshold_m: float = .065
    guard_gain_per_s2: float = 110.0
    # Aerodynamic control model; commands incremental lift via control surfaces
    lift_cancellation_fraction: float = .65
    lift_actuator_limit_N: float = 135000.0
    lift_actuator_slew_Nps: float = 780000.0
    lift_actuator_tau_s: float = .085
    gust_measurement_delay_s: float = .045
    # Test intervention
    disable_active_at_s: float | None = None
    additional_sensor_delay_s: float = 0.0


def gust_series(seed: int, suite: str, p: Model = Model()) -> np.ndarray:
    if suite not in SUITES: raise ValueError('Unknown suite')
    g = np.zeros(N, dtype=float)
    t = np.arange(N) * DT
    rng = np.random.default_rng(seed)
    for _ in range(10):
        center = rng.uniform(1.0, DURATION-1.0)
        width = rng.uniform(.10, .67) * (.78 if suite == 'stress' else 1.0)
        amp = rng.uniform(.2, 2.2) * rng.choice((-1., 1.))
        g += amp * np.exp(-.5 * ((t-center)/width)**2)
    # Unseen family of gusts with step-like shear and time-varying frequencies.
    if suite != 'train':
        c = rng.uniform(3, 16)
        amp = rng.uniform(.3,1.5) * rng.choice((-1.,1.))
        # finite difference of tanh creates a smooth finite-duration shear pulse
        g += .5*amp*(np.tanh((t-c)/.13)-np.tanh((t-c-rng.uniform(.4,1.8))/.13))
        g += .14*np.sin(2*np.pi*(.7*t+.06*t*t) + rng.uniform(0,6.28))
    if suite == 'stress': g *= 1.35
    return g


def actuator(prev: float, wanted: float, tau: float, slew: float, cap: float) -> float:
    wanted = max(-cap,min(cap,wanted))
    dv = (wanted-prev)*DT/tau
    return max(-cap,min(cap,prev+max(-slew*DT,min(slew*DT,dv))))


def simulate(wind: np.ndarray, mode: str, p: Model=Model(), *, trace: bool=False):
    if mode not in MODES: raise ValueError(f'bad mode {mode}')
    if len(wind) != N or not np.all(np.isfinite(wind)): raise ValueError('bad input')
    active = mode in ('active_only','hybrid')
    compliant = mode in ('passive_only','hybrid')
    rigid_cabin = mode == 'rigid_reference'
    effective_frame_mass = p.mass_frame + p.mass_cabin if rigid_cabin else p.mass_frame
    k = p.compliant_wing_N_per_m if compliant else p.stiff_wing_N_per_m
    zeta = p.compliant_wing_zeta if compliant else p.stiff_wing_zeta
    # Reduced mass for relative vertical wing/frame motion
    reduced = p.mass_wing*effective_frame_mass/(p.mass_wing+effective_frame_mass)
    c = 2*zeta*np.sqrt(k*reduced)
    cw = 2*np.pi*p.cabin_freq_Hz
    kc = p.mass_cabin*cw*cw
    cc = 2*p.cabin_damping_ratio*p.mass_cabin*cw
    n_delay=max(1,int(round((p.gust_measurement_delay_s+p.additional_sensor_delay_s)/DT)))
    hist=deque([0.0]*n_delay, maxlen=n_delay)
    r=rdot=z=zdot=v_frame=0.
    lift_u=cabin_u=0.
    trace_data = {'time_s': [], 'gust_ms': [], 'frame_acc_ms2': [], 'cabin_acc_ms2': [],
                  'wing_relative_m': [], 'cabin_relative_m': [], 'lift_command_N': [], 'cabin_command_N': []} if trace else None
    n_fail_w=n_fail_c=0; mx_r=mx_z=mx_load=mx_lift=mx_cab=0.
    sum_a2=sum_frame2=sum_lift_abs=sum_cab_abs=0.
    max_acc=0.; cabin_actuator_energy_j=0.
    for i,w in enumerate(wind):
        now=i*DT
        obs=hist[0]
        hist.append(float(w))
        alive=p.disable_active_at_s is None or now<p.disable_active_at_s
        lift_target = -p.lift_cancellation_fraction * p.aero_gain_N_per_ms * obs if active and alive else 0.
        lift_u=actuator(lift_u,lift_target,p.lift_actuator_tau_s,p.lift_actuator_slew_Nps,p.lift_actuator_limit_N)
        wing_v=v_frame+rdot
        aero = p.aero_gain_N_per_ms*(w-wing_v) + lift_u
        structural=k*r+c*rdot
        if rigid_cabin:
            cabin_force=0.
            cabin_u=0.
        else:
            cabin_v=v_frame+zdot
            # Explicit feedback based on measured/modelled prior state, not future gusts
            pred=z+.12*zdot
            extra=max(0.,abs(pred)-p.guard_threshold_m)
            guard=-np.sign(pred)*p.guard_gain_per_s2*extra
            aim_acc=-p.cabin_skyhook_gain_per_s*cabin_v+guard if alive else 0.
            cabin_u=actuator(cabin_u,aim_acc*p.mass_cabin,p.cabin_actuator_tau_s,
                             p.cabin_actuator_slew_Nps,p.cabin_actuator_limit_N)
            cabin_force=-kc*z-cc*zdot+cabin_u
        a_wing=(aero-structural)/p.mass_wing
        a_frame=(structural-cabin_force)/effective_frame_mass
        if rigid_cabin:
            a_cab=a_frame
            z=zdot=0.
        else:
            a_cab=cabin_force/p.mass_cabin
            zdot+=(a_cab-a_frame)*DT
            z+=zdot*DT
        rdot+=(a_wing-a_frame)*DT
        r+=rdot*DT
        v_frame+=a_frame*DT
        max_acc=max(max_acc,abs(a_cab))
        mx_r=max(mx_r,abs(r));mx_z=max(mx_z,abs(z))
        mx_load=max(mx_load,abs(structural))
        mx_lift=max(mx_lift,abs(lift_u)); mx_cab=max(mx_cab,abs(cabin_u))
        sum_a2+=a_cab*a_cab;sum_frame2+=a_frame*a_frame
        sum_lift_abs+=abs(lift_u);sum_cab_abs+=abs(cabin_u)
        cabin_actuator_energy_j+=abs(cabin_u*zdot)*DT  # mechanical-work proxy only
        if trace and (i%4==0):
            for name,value in zip(trace_data,(now,w,a_frame,a_cab,r,z,lift_u,cabin_u)):
                trace_data[name].append(value)
    out = {'mode':mode,'rms_cabin_acc_ms2':float(np.sqrt(sum_a2/N)),
        'peak_cabin_acc_ms2':max_acc,'rms_frame_acc_ms2':float(np.sqrt(sum_frame2/N)),
        'max_cabin_travel_m':mx_z,'cabin_travel_failure':int(mx_z>p.suspension_limit_m),
        'max_wing_deflection_m':mx_r,'wing_deflection_failure':int(mx_r>p.wing_motion_limit_m),
        'max_structural_joint_force_N':mx_load,'max_lift_control_N':mx_lift,
        'max_cabin_control_N':mx_cab,'mean_abs_lift_control_N':sum_lift_abs/N,
        'mean_abs_cabin_control_N':sum_cab_abs/N,
        'cabin_mechanical_work_proxy_J':cabin_actuator_energy_j}
    return (out,trace_data) if trace else out


def run_suite(suite='unseen', scenarios=200, p: Model=Model()):
    if suite not in SUITES: raise ValueError('bad suite')
    if scenarios < 1: raise ValueError('scenarios must be positive')
    bases={'train':1000,'unseen':9000,'stress':19000,'delay':29000,'failure':39000}
    kw={}
    if suite=='delay': p=replace(p,additional_sensor_delay_s=.20)
    if suite=='failure': p=replace(p,disable_active_at_s=11.0)
    rows=[]
    for seed in range(bases[suite], bases[suite]+scenarios):
        w=gust_series(seed,suite,p)
        for mode in MODES:
            d=simulate(w,mode,p)
            d.update({'scenario_seed':seed,'suite':suite})
            rows.append(d)
    return rows


def print_summary(rows, p=Model()):
    suite=rows[0]['suite'];n=len(rows)//len(MODES)
    print(f'V4 dimensional wing/frame/cabin toy model | suite={suite} | scenarios={n}')
    print('MODE                cabin RMS  P95 peak  max cabin m  cabin fails  max wing m  wing fails')
    for mode in MODES:
        a=[r for r in rows if r['mode']==mode]
        print(f'{mode:20} {mean(x["rms_cabin_acc_ms2"] for x in a):9.4f}'
              f' {np.percentile([x["peak_cabin_acc_ms2"] for x in a],95):9.3f}'
              f' {max(x["max_cabin_travel_m"] for x in a):12.3f}'
              f' {sum(x["cabin_travel_failure"] for x in a):8}/{len(a):<3}'
              f' {max(x["max_wing_deflection_m"] for x in a):11.3f}'
              f' {sum(x["wing_deflection_failure"] for x in a):8}/{len(a):<3}')
    print('Limitations: 1D/linear aerodynamic force proxy; no CFD, bending-torsion flutter,'
          ' contact-stop physics, validated material, sensor noise, power supply or flight tests.')


def main():
    a=argparse.ArgumentParser(description=__doc__)
    a.add_argument('--suite', choices=SUITES, default='unseen')
    a.add_argument('--scenarios',type=int,default=200)
    a.add_argument('--output',type=Path)
    args=a.parse_args()
    rows=run_suite(args.suite,args.scenarios)
    print_summary(rows)
    target=args.output or HERE/f'results_{args.suite}.csv'
    target.parent.mkdir(parents=True,exist_ok=True)
    with target.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    print('Saved:',target)

if __name__=='__main__': main()

#!/usr/bin/env python3
"""Toy 1D cabin suspension test for a dual-shell, morphing-aircraft concept.

This is NOT validated aerospace engineering or a certification analysis.
The outer morphing shell is NOT explicitly modelled. The acceleration of the
intermediate load-bearing frame is treated as the disturbance input.
All structural parameters are hypothetical and the wind events are synthetic.
"""
import csv
from pathlib import Path
import numpy as np

OUT = Path(__file__).resolve().parent
DT = 0.01
T = np.arange(0, 30, DT)
N = 200
TRAVEL_LIMIT_M = 0.12
MAX_ACTUATOR_ACCEL = 1.6  # m/s^2, equivalent to F/m; hypothetical


def disturbance(seed):
    """Smooth, oscillatory frame-acceleration pulses, NOT validated weather."""
    r = np.random.default_rng(seed)
    a = np.zeros_like(T)
    for _ in range(8):
        center = r.uniform(2, 28)
        width = r.uniform(0.20, 1.30)
        freq = r.uniform(0.35, 2.8)
        amp = r.uniform(0.25, 2.5)
        a += amp * np.exp(-0.5 * ((T-center)/width)**2) * np.sin(2*np.pi*freq*(T-center))
    return a


def simulate(acc_frame, mode):
    """Base-excited spring/damper mass + optional bounded skyhook actuation.

    Relative displacement z = x_cabin-x_frame.
    z_ddot = a_cabin - a_frame.
    Passive a_cabin = -omega^2*z - 2*zeta*omega*z_dot.
    In hybrid case, active a = -g * v_cabin (inertial skyhook), saturated.
    Integrator is explicit semi-implicit Euler; this model has no rigid stops.
    """
    if mode == 'rigid':
        return acc_frame.copy(), 0.0, 0.0, 0
    omega = 2*np.pi*0.8
    damping = 0.28
    z = v_rel = v_frame = 0.0
    cabin_acc = np.zeros_like(acc_frame)
    maxz = maxu = 0.0
    exceed_steps = 0
    for i, a_frame in enumerate(acc_frame):
        v_frame += a_frame * DT
        a_passive = -omega**2 * z - 2*damping*omega*v_rel
        control = 0.0
        if mode == 'hybrid':
            # A sensor estimates absolute cabin velocity; no prediction/training.
            v_cabin = v_frame+v_rel
            control = np.clip(-2.0*v_cabin, -MAX_ACTUATOR_ACCEL, MAX_ACTUATOR_ACCEL)
        a_c = a_passive + control
        v_rel += (a_c-a_frame)*DT
        z += v_rel*DT
        cabin_acc[i] = a_c
        maxz = max(maxz, abs(z))
        maxu = max(maxu, abs(control))
        exceed_steps += abs(z) > TRAVEL_LIMIT_M
    return cabin_acc, maxz, maxu, exceed_steps


def main():
    rows=[]
    for seed in range(1000,1000+N):
        a=disturbance(seed)
        for mode in ('rigid','passive','hybrid'):
            acc,z,u,exceeds=simulate(a,mode)
            rows.append({'seed':seed,'mode':mode,
                         'rms_cabin_acc_ms2':float(np.sqrt(np.mean(acc**2))),
                         'peak_abs_cabin_acc_ms2':float(np.max(np.abs(acc))),
                         'maximum_relative_travel_m':z,
                         'maximum_command_acc_ms2':u,
                         'any_travel_limit_exceeded':int(exceeds>0)})
    file=OUT/'suspension_results.csv'
    with file.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=rows[0].keys());w.writeheader();w.writerows(rows)
    print('Synthetic 1D cabin-suspension comparison: 200 seeds, same disturbances in each mode')
    for mode in ('rigid','passive','hybrid'):
        subset=[r for r in rows if r['mode']==mode]
        avg=np.mean([r['rms_cabin_acc_ms2'] for r in subset])
        peak=np.percentile([r['peak_abs_cabin_acc_ms2'] for r in subset],95)
        travel=np.max([r['maximum_relative_travel_m'] for r in subset])
        violations=sum(r['any_travel_limit_exceeded'] for r in subset)
        print(f'{mode:8} mean RMS={avg:.4f} m/s^2  P95 peak={peak:.4f} m/s^2  '
              f'max travel={travel:.3f} m  scenarios over {TRAVEL_LIMIT_M:.2f}m travel={violations}/{N}')
    print('Saved:',file)
    print('CAUTION: No 6-DOF dynamics, load transmission, controller/sensor failures, power, CFD or validated materials.')

if __name__=='__main__':
    main()

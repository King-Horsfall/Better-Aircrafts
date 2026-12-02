#!/usr/bin/env python3
"""Reproducible, CAUSAL, 1D coupled shell-frame-cabin thought experiment.

NOT aerospace CFD, flight data, 6-DOF flight mechanics, trained AI, or certification.
The morphing shell is an abstract acceleration-equivalent disturbance compensator,
not a simulated changing aerodynamic shape. Spring/damper represents the *incremental*
vertical cabin suspension about trimmed flight. All parameters are hypothetical.

Run from project root:
    python3 coupled_v3/coupled_aircraft_v3.py
    python3 coupled_v3/coupled_aircraft_v3.py --suite stress
    python3 coupled_v3/coupled_aircraft_v3.py --suite failure
    python3 coupled_v3/coupled_aircraft_v3.py --suite delay
    python3 coupled_v3/plot_v3.py
"""
from __future__ import annotations

import argparse
import csv
from collections import deque
from dataclasses import dataclass
from pathlib import Path

import numpy as np

try:
    from suspension_experiment.hybrid_suspension_v2 import disturbance as v2_disturbance
except ModuleNotFoundError:
    # Allows direct script invocation from the project root without installation.
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'suspension_experiment'))
    from hybrid_suspension_v2 import disturbance as v2_disturbance

ROOT = Path(__file__).resolve().parent
DT = 0.01
N = 3000
LIMIT = 0.12
MODES = ('baseline_rigid', 'morph_only', 'isolation_only', 'coordinated')


@dataclass(frozen=True)
class Parameters:
    omega: float = 2 * np.pi * 0.8
    damping_ratio: float = 0.28
    cabin_mass_kg: float = 20_000.0
    suspension_accel_cap: float = 1.6  # m/s^2, *additional* force / capsule mass
    suspension_tau: float = 0.06  # actuator time constant, assumed
    suspension_slew: float = 18.0  # acceleration-command rate, m/s^3
    skyhook_gain: float = 3.0  # 1/s
    guard_start: float = 0.05  # m
    guard_gain: float = 100.0  # 1/s^2
    guard_velocity_gain: float = 2.0  # 1/s
    preview_s: float = 0.20  # displacement extrapolation, no future measurements
    morph_gain: float = 0.50  # fraction of measured external acceleration requested
    morph_cap: float = 0.9  # m/s^2 disturbance cancellation equivalent
    morph_tau: float = 0.08  # s
    morph_slew: float = 10.0  # m/s^3
    morph_measurement_delay_s: float = 0.03  # s; causal gust estimate
    stroke_limit: float = LIMIT


def limited_first_order(current: float, target: float, tau: float, slew: float, cap: float) -> float:
    """One timestep of causal first-order actuator with magnitude and rate limits."""
    target = max(-cap, min(cap, target))
    raw_delta = DT * (target - current) / tau
    bounded_delta = max(-slew * DT, min(slew * DT, raw_delta))
    return max(-cap, min(cap, current + bounded_delta))


def simulate(gust: np.ndarray, mode: str, p: Parameters = Parameters(),
             *, shell_failure_at: float | None = None,
             suspension_failure_at: float | None = None,
             extra_delay_s: float = 0.0,
             return_trace: bool = False):
    if mode not in MODES:
        raise ValueError(f'Unknown mode {mode!r}')
    if not np.isfinite(gust).all():
        raise ValueError('Gust must be finite')
    morph_enabled = mode in ('morph_only', 'coordinated')
    isolated = mode in ('isolation_only', 'coordinated')
    n = len(gust)
    delay_steps = max(1, int(round((p.morph_measurement_delay_s + extra_delay_s) / DT)))
    history = deque([0.0] * delay_steps, maxlen=delay_steps)
    z = v = v_frame = 0.0
    morph_u = suspension_u = 0.0
    max_travel = max_morph = max_susp = 0.0
    a_c_arr = np.zeros(n)
    a_f_arr = np.zeros(n)
    z_arr = np.zeros(n)
    u_m_arr = np.zeros(n)
    u_s_arr = np.zeros(n)
    for i, external in enumerate(gust):
        now = i * DT
        # Apply *past* gust estimate, not perfect foresight of the present event.
        observed = history[0]
        history.append(float(external))
        shell_ok = morph_enabled and (shell_failure_at is None or now < shell_failure_at)
        morph_target = p.morph_gain * observed if shell_ok else 0.0
        morph_u = limited_first_order(morph_u, morph_target, p.morph_tau, p.morph_slew, p.morph_cap)
        a_frame = float(external) - morph_u
        v_frame += a_frame * DT
        if isolated:
            a_passive = -(p.omega ** 2) * z - 2 * p.damping_ratio * p.omega * v
            # Causal feedback from state at prior timestep. Displacement extrapolation only.
            project = z + p.preview_s * v
            over = max(0.0, abs(project) - p.guard_start)
            guard = -p.guard_gain * (1 if project > 0 else -1 if project < 0 else 0) * over
            if over > 0:
                guard -= p.guard_velocity_gain * v
            desired = -p.skyhook_gain * (v_frame + v) + guard
            if suspension_failure_at is not None and now >= suspension_failure_at:
                desired = 0.0
            suspension_u = limited_first_order(suspension_u, desired,
                                                p.suspension_tau, p.suspension_slew,
                                                p.suspension_accel_cap)
            a_cabin = a_passive + suspension_u
            v += (a_cabin - a_frame) * DT
            z += v * DT
        else:
            a_cabin = a_frame
            z = v = suspension_u = 0.0
        a_c_arr[i] = a_cabin
        a_f_arr[i] = a_frame
        z_arr[i] = z
        u_m_arr[i] = morph_u
        u_s_arr[i] = suspension_u
        max_travel = max(max_travel, abs(z))
        max_morph = max(max_morph, abs(morph_u))
        max_susp = max(max_susp, abs(suspension_u))
    summary = {
        'mode': mode,
        'rms_cabin_acc_ms2': float(np.sqrt(np.mean(a_c_arr ** 2))),
        'peak_abs_cabin_acc_ms2': float(np.max(np.abs(a_c_arr))),
        'rms_frame_acc_ms2': float(np.sqrt(np.mean(a_f_arr ** 2))),
        'maximum_relative_travel_m': float(max_travel),
        'travel_limit_violated': int(max_travel > p.stroke_limit),
        'max_morph_equiv_acc_ms2': float(max_morph),
        'rms_morph_equiv_acc_ms2': float(np.sqrt(np.mean(u_m_arr ** 2))),
        'max_susp_command_acc_ms2': float(max_susp),
        'rms_susp_command_acc_ms2': float(np.sqrt(np.mean(u_s_arr ** 2))),
        'max_susp_actuator_force_N_assumed_20t': float(max_susp * p.cabin_mass_kg),
    }
    if return_trace:
        return summary, {'time_s': np.arange(n) * DT, 'gust_ms2': gust,
                         'frame_acc_ms2': a_f_arr, 'cabin_acc_ms2': a_c_arr,
                         'cabin_relative_m': z_arr, 'morph_equiv_ms2': u_m_arr,
                         'suspension_u_ms2': u_s_arr}
    return summary


def run_experiment(*, suite: str = 'nominal', seeds: int = 200):
    if suite not in ('nominal', 'stress', 'failure', 'delay'):
        raise ValueError('Unknown test suite')
    start = {'nominal': 1000, 'stress': 4000, 'failure': 1000, 'delay': 7000}[suite]
    scale = {'nominal': 1.0, 'stress': 1.25, 'failure': 1.0, 'delay': 1.0}[suite]
    kw = {'failure': {'shell_failure_at': 15.0, 'suspension_failure_at': 15.0},
          'delay': {'extra_delay_s': .2}}.get(suite, {})
    rows = []
    for seed in range(start, start + seeds):
        gust = v2_disturbance(seed, scale=scale)
        for mode in MODES:
            result = simulate(gust, mode, **kw)
            result.update({'seed': seed, 'suite': suite, 'gust_scale': scale})
            rows.append(result)
    return rows


def summarize(rows):
    from statistics import mean
    print(f"Coupled V3 (synthetic 1D) | suite={rows[0]['suite']} | seeds={len(rows)//4} | stroke limit={LIMIT:.2f} m")
    print('MODE             mean RMS cabin    P95 peak cabin   max travel  travel fails    mean RMS frame')
    for mode in MODES:
        subset = [x for x in rows if x['mode'] == mode]
        print(f'{mode:18} {mean(x["rms_cabin_acc_ms2"] for x in subset):14.4f}'
              f' {np.percentile([x["peak_abs_cabin_acc_ms2"] for x in subset], 95):17.4f}'
              f' {max(x["maximum_relative_travel_m"] for x in subset):11.3f}'
              f' {sum(x["travel_limit_violated"] for x in subset):9}/{len(subset):<5}'
              f' {mean(x["rms_frame_acc_ms2"] for x in subset):16.4f}')
    look = {m: mean(x['rms_cabin_acc_ms2'] for x in rows if x['mode'] == m) for m in MODES}
    print('Comparison is conditional on these chosen parameters. ' 
          'No CFD, actual changing airfoil, 6-DOF, structural checks, contact stops, or power model.')
    print(f"Coordinated RMS improvement over rigid: {100*(1-look['coordinated']/look['baseline_rigid']):.1f}%")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--suite', choices=('nominal','stress','failure','delay'), default='nominal')
    ap.add_argument('--scenarios', type=int, default=200)
    ap.add_argument('--output', type=Path, default=None)
    args = ap.parse_args()
    if args.scenarios <= 0: ap.error('Scenarios must be positive')
    rows = run_experiment(suite=args.suite, seeds=args.scenarios)
    summarize(rows)
    output = args.output or ROOT / f'results_{args.suite}.csv'
    with output.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
    print('Saved:', output)


if __name__ == '__main__':
    main()

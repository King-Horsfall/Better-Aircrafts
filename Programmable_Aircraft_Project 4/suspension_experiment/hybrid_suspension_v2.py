#!/usr/bin/env python3
"""Constrained-lookahead toy cabin-isolation experiment (Version 2).

Uses synthetic base acceleration and a 1D spring/damper model. This IS NOT
validated aerospace engineering, CFD, a fully model-predictive controller,
or a trained AI. Shape morphing and 6-DOF dynamics are NOT modelled.

Example:
    python suspension_experiment/hybrid_suspension_v2.py
    python suspension_experiment/hybrid_suspension_v2.py --seed-start 4000 --gust-scale 1.25
    python suspension_experiment/hybrid_suspension_v2.py --failure-at 15

Reproduces original baseline rigid / passive / hybrid values when run with
200 scenarios, seed-start 1000, gust-scale 1, and without failure.
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path
import numpy as np

OUT = Path(__file__).resolve().parent
DT = 0.01
DURATION_S = 30.0
TIMES = np.arange(0, DURATION_S, DT)
TRAVEL_LIMIT_M = 0.12
ACTUATOR_ACCEL_LIMIT = 1.6  # m/s^2, hypothetical available F / capsule mass
CAPSULE_MASS_KG = 20_000.0  # illustrative only; not sizing a real passenger aircraft
OMEGA = 2 * np.pi * 0.8
DAMPING = 0.28

# Values chosen in a preliminary parameter exploration. These are NOT
# independently verified or derived from aircraft materials.
SKYHOOK_GAIN = 3.0
SOFT_GUARD_START_M = 0.05
GUARD_GAIN = 100.0
GUARD_RELATIVE_VELOCITY_GAIN = 2.0
LOOKAHEAD_S = 0.20


def disturbance(seed: int, scale: float = 1.0) -> np.ndarray:
    """Smooth synthetic, oscillatory frame acceleration pulses (not flight weather)."""
    r = np.random.default_rng(seed)
    a = np.zeros_like(TIMES)
    for _ in range(8):
        center = r.uniform(2, 28)
        width = r.uniform(0.20, 1.30)
        frequency = r.uniform(0.35, 2.8)
        amplitude = r.uniform(0.25, 2.5)
        a += amplitude * np.exp(-0.5 * ((TIMES-center) / width)**2) * np.sin(
            2 * np.pi * frequency * (TIMES-center)
        )
    return scale * a


def simulate(base_acc: np.ndarray, mode: str, failure_at_s: float | None = None):
    """Semi-implicit Euler integration; zero initial relative movement.

    z = x_cabin - x_frame; v = dz/dt.
    z_ddot = a_cabin - a_frame
    a_cabin = -omega^2*z - 2*zeta*omega*v + u
    """
    if mode == "rigid":
        return base_acc.copy(), 0.0, 0.0, 0.0, 0.0
    z = v = v_frame = 0.0
    max_z = max_u = 0.0
    square_control_sum = 0.0
    max_force = 0.0
    acc = np.zeros_like(base_acc)
    for i, af in enumerate(base_acc):
        v_frame += af * DT
        a_passive = -(OMEGA**2) * z - 2 * DAMPING * OMEGA * v
        u = 0.0
        if mode in ("hybrid", "v2") and (failure_at_s is None or i * DT < failure_at_s):
            cabin_velocity = v_frame + v
            if mode == "hybrid":
                command = -2.0 * cabin_velocity
            else:
                # One-step kinematic extrapolation; NOT optimisation MPC.
                projected = z + LOOKAHEAD_S * v
                over = max(0.0, abs(projected) - SOFT_GUARD_START_M)
                guard = -(GUARD_GAIN * np.sign(projected) * over +
                          GUARD_RELATIVE_VELOCITY_GAIN * v * (over > 0.0))
                command = -SKYHOOK_GAIN * cabin_velocity + guard
            u = max(-ACTUATOR_ACCEL_LIMIT, min(ACTUATOR_ACCEL_LIMIT, command))
        cabin_acc = a_passive + u
        v += (cabin_acc - af) * DT
        z += v * DT
        acc[i] = cabin_acc
        max_z = max(max_z, abs(z))
        max_u = max(max_u, abs(u))
        square_control_sum += u * u
        max_force = max(max_force, abs(u) * CAPSULE_MASS_KG)
    return acc, max_z, max_u, square_control_sum / len(base_acc), max_force


def record(seed: int, mode: str, a: np.ndarray, failure_at_s):
    acc, z, max_u, control_effort, max_force = simulate(a, mode, failure_at_s)
    return {
        "seed": seed,
        "mode": mode,
        "rms_cabin_acc_ms2": float(np.sqrt(np.mean(acc**2))),
        "peak_abs_cabin_acc_ms2": float(np.max(np.abs(acc))),
        "maximum_relative_travel_m": z,
        "maximum_command_acc_ms2": max_u,
        "mean_squared_command_acc_proxy_m2s4": control_effort,
        "max_actuator_force_N_assuming_20t": max_force,
        "any_travel_limit_exceeded": int(z > TRAVEL_LIMIT_M),
    }


def compare(rows: list[dict], n: int):
    print(f"Synthetic 1D suspension test: {n} matched disturbances; stroke limit {TRAVEL_LIMIT_M:.2f} m")
    print("MODE        MEAN RMS (m/s^2)  P95 PEAK (m/s^2)  MAX TRAVEL (m)  LIMIT FAILURES")
    for mode in ("rigid", "passive", "hybrid", "v2"):
        subset = [r for r in rows if r["mode"] == mode]
        rms = np.mean([r["rms_cabin_acc_ms2"] for r in subset])
        p95 = np.percentile([r["peak_abs_cabin_acc_ms2"] for r in subset], 95)
        max_travel = max(r["maximum_relative_travel_m"] for r in subset)
        bad = sum(r["any_travel_limit_exceeded"] for r in subset)
        print(f"{mode:10} {rms:16.4f}  {p95:16.4f}  {max_travel:14.3f}  {bad:4}/{n}")
    rigid = np.mean([r["rms_cabin_acc_ms2"] for r in rows if r["mode"] == "rigid"])
    hybrid = np.mean([r["rms_cabin_acc_ms2"] for r in rows if r["mode"] == "hybrid"])
    v2 = np.mean([r["rms_cabin_acc_ms2"] for r in rows if r["mode"] == "v2"])
    print(f"V2 mean RMS reduction versus rigid:  {100 * (1-v2/rigid):.1f}%")
    print(f"V2 mean RMS reduction versus hybrid: {100 * (1-v2/hybrid):.1f}%")
    print(f"Hypothetical max commanded force: {CAPSULE_MASS_KG * ACTUATOR_ACCEL_LIMIT / 1000:.1f} kN for a 20,000 kg capsule")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--scenarios", type=int, default=200, help="Number of simulated gust seeds")
    parser.add_argument("--seed-start", type=int, default=1000, help="First random seed")
    parser.add_argument("--gust-scale", type=float, default=1.0, help="Multiply frame acceleration amplitudes")
    parser.add_argument("--failure-at", type=float, default=None,
                        help="Turn OFF active control after N seconds, retaining passive spring and damper")
    parser.add_argument("--output", type=Path, default=None, help="Override output CSV path")
    args = parser.parse_args()
    if args.scenarios < 1 or args.gust_scale <= 0 or (args.failure_at is not None and args.failure_at < 0):
        parser.error("scenarios must be positive, gust-scale must be positive, failure-at must be nonnegative")

    results = []
    for seed in range(args.seed_start, args.seed_start + args.scenarios):
        a = disturbance(seed, args.gust_scale)
        for mode in ("rigid", "passive", "hybrid", "v2"):
            results.append(record(seed, mode, a, args.failure_at))
    compare(results, args.scenarios)
    output = args.output or OUT / "suspension_v2_results.csv"
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=results[0].keys())
        writer.writeheader()
        writer.writerows(results)
    print("Saved:", output)
    print("CAUTION: No CFD, real meteorology, actuator dynamics/power/heat, physical end stops, 6-DOF or verified airframe.")
    print("A zero-violation run is not a guarantee; vary seed, gust-scale and failure-at to challenge it.")


if __name__ == "__main__":
    main()

"""Measure the X3's braking distance and time under the BRAKE setpoint.

The drone cruises straight at a fixed speed in an empty scene, then the
flight adapter switches to BRAKE (zero velocity), all in lockstep with the
same 2 ms setpoint period as the closed loop. Braking distance is the
farthest the drone travels along its path after the BRAKE setpoint is sent;
braking time is from then until its speed stays under STOPPED_MPS.

Usage (after `source scripts/sim_env.sh`):
    python -m sim.brake_test --speeds 1.5 2.0 2.5 3.0 3.5 4.0 --seeds 1 2 3
"""

from __future__ import annotations

import argparse
import dataclasses
import json
import shutil
import sys
from pathlib import Path

import numpy as np

from sim.flight_driver import SETTLE_S, State, brake_command, command
from sim.lockstep import NS_PER_S, STEP_NS, Plant, isolate
from sim.scenario_config import ACCEL_LIMIT_MPS2, load
from sim.world_builder import build_world, start_position, write_textures

REPO_ROOT = Path(__file__).resolve().parents[1]
# An S1 config with its obstacle removed: walls background, no yaw, no fault.
BASE_CONFIG = REPO_ROOT / "sim" / "scenarios" / "dev" / "s1_pole30_v20.toml"
CRUISE_EXTRA_S = 2.5
AFTER_BRAKE_S = 4.0
STOPPED_MPS = 0.05
SPEED_WINDOW_STEPS = 10  # speed from positions 20 ms apart


def fly(speed_mps: float, seed: int, out_dir: Path) -> dict:
    s = dataclasses.replace(load(BASE_CONFIG), speed_mps=speed_mps, obstacles=(), duration_s=60.0)
    world = out_dir / "world.sdf"
    world.write_text(build_world(s, seed, write_textures(REPO_ROOT / "build" / "textures")))
    start_xy = start_position(s, seed)
    cruise_s = speed_mps / ACCEL_LIMIT_MPS2 + CRUISE_EXTRA_S
    plant = Plant(world, out_dir)
    states: list[State] = []
    brake_step = None
    try:
        plant.wait_ready()
        settle_steps = round(SETTLE_S * NS_PER_S / STEP_NS)
        cruise_steps = round(cruise_s * NS_PER_S / STEP_NS)
        after_steps = round(AFTER_BRAKE_S * NS_PER_S / STEP_NS)
        state = plant.step()
        for k in range(settle_steps + cruise_steps + after_steps):
            if k < settle_steps:
                c = command(s, state, start_xy, None)
            elif k < settle_steps + cruise_steps:
                c = command(s, state, start_xy, (k - settle_steps) * STEP_NS / NS_PER_S)
            else:
                if brake_step is None:
                    brake_step = len(states)
                c = brake_command(state)
            states.append(state)
            plant.send(c)
            state = plant.step()
        states.append(state)
    finally:
        plant.close()
    return analyse(states, brake_step, speed_mps, seed)


def analyse(states: list[State], brake_step: int, speed_mps: float, seed: int) -> dict:
    t = np.array([s.t_ns for s in states], np.int64) / NS_PER_S
    xy = np.array([(s.x_m, s.y_m) for s in states])
    n = SPEED_WINDOW_STEPS
    v = np.full(len(t), np.nan)
    v[n:] = np.hypot(*(xy[n:] - xy[:-n]).T) / (t[n:] - t[:-n])
    heading = (xy[brake_step] - xy[brake_step - n]) / np.linalg.norm(xy[brake_step] - xy[brake_step - n])
    along = (xy[brake_step:] - xy[brake_step]) @ heading
    moving = np.flatnonzero(v[brake_step:] >= STOPPED_MPS)
    stop = brake_step + (moving[-1] + 1 if moving.size else 0)
    return {
        "speed_set_mps": speed_mps,
        "seed": seed,
        "speed_at_brake_mps": round(float(v[brake_step]), 4),
        "brake_distance_m": round(float(along.max()), 4),
        "brake_time_s": round(float(t[stop] - t[brake_step]), 4),
        "settle_drift_m": round(float(along[-1] - along.max()), 4),
    }


def summarise(rows: list[dict]) -> None:
    """Per set speed: every run, then the worst case, which is what R1 uses."""
    print(f"{'set m/s':>8} {'seed':>5} {'v at brake':>10} {'d_brake m':>9} {'t_brake s':>9} {'d/v s':>6}")
    for speed in sorted({r["speed_set_mps"] for r in rows}):
        runs = sorted((r for r in rows if r["speed_set_mps"] == speed), key=lambda r: r["seed"])
        for r in runs:
            print(f"{speed:8.1f} {r['seed']:5d} {r['speed_at_brake_mps']:10.3f} {r['brake_distance_m']:9.3f} "
                  f"{r['brake_time_s']:9.3f} {r['brake_distance_m'] / r['speed_at_brake_mps']:6.3f}")
        d = [r["brake_distance_m"] for r in runs]
        print(f"{speed:8.1f}   max over {len(runs)} runs: d_brake {max(d):.3f} m, spread {max(d) - min(d):.3f} m, "
              f"t_brake {max(r['brake_time_s'] for r in runs):.3f} s")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--speeds", type=float, nargs="+", default=[])
    parser.add_argument("--seeds", type=int, nargs="+", default=[])
    parser.add_argument("--slot", type=int, default=0, help="isolation slot for parallel runs")
    parser.add_argument("--json", type=Path, help="append one JSON line per run here")
    parser.add_argument("--summarise", type=Path, help="print the table for a JSON-lines file and exit")
    args = parser.parse_args(argv)
    if args.summarise:
        summarise([json.loads(line) for line in args.summarise.read_text().splitlines() if line.strip()])
        return 0
    isolate(args.slot)
    for speed in args.speeds:
        for seed in args.seeds:
            run_dir = REPO_ROOT / "build" / "brake" / f"v{speed:.1f}_{seed}"
            shutil.rmtree(run_dir, ignore_errors=True)
            run_dir.mkdir(parents=True)
            row = fly(speed, seed, run_dir)
            print(json.dumps(row), flush=True)
            if args.json:
                with args.json.open("a") as f:
                    f.write(json.dumps(row) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())

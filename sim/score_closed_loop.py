"""Score closed-loop runs against ground truth. The only closed-loop code that reads it.

Usage: python -m sim.score_closed_loop sim/runs/rtl/*/ [--detector-label rtl]

Rules (docs/VERIFICATION.md, results/phase-5/gate.md):
- The brake time is the first step whose command is BRAKE after CRUISE; it is
  the time the flight adapter first flies BRAKE. A BRAKE caused by a source
  timeout is a fault brake, not an alarm.
- Lead time: from the brake time to the impact the drone would have had on
  its path at that time: the distance along its velocity until the X3
  footprint touches an obstacle, over its speed.
- Required lead (R1): d_brake(v)/v + 0.3 s with d_brake from sim/braking.py at
  the speed at the brake time. A hit is an alarm in time and no earlier than
  EARLY_WINDOW_S before impact (decision 30); anything else on a collision
  course is a miss.
- False action: an alarm brake with no collision course, counted up to the
  scenario's end, or up to the fault in S7. The R2 rate divides by the time
  spent cruising, since a latched brake cannot make another.
- Stopped: speed under STOPPED_MPS. Faded: in the run's last FADE_WINDOW_S the
  plugin's event rate is under FADE_RATIO of its rate in the FADE_WINDOW_S
  before the brake, and no decision alarms. Stayed stopped: from the stop to
  the end of the run the command stays BRAKE, the drone moves less than
  STAY_RADIUS_M from where it stopped, that lasts at least STAY_MIN_S, and
  events faded, so only the latch is holding the brake.
- A run whose drone never reaches FLOWN_FRACTION of its speed is invalid
  (its setpoints did not reach Gazebo) and is listed apart, not scored.
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from sim.braking import LEAD_MARGIN_S, required_lead_s
from sim.scenario_config import BOX_WIDTH_M, Obstacle, Scenario, load
from sim.world_builder import BOX_DEPTH_M
from sim.x3_size import X3_FOOTPRINT_RADIUS_M

REPO_ROOT = Path(__file__).resolve().parents[1]
NS_PER_S = 1_000_000_000
ACT_CRUISE, ACT_BRAKE = 0, 1
EARLY_WINDOW_S = 3.0
STOPPED_MPS = 0.05
STAY_RADIUS_M = 0.25
STAY_MIN_S = 2.0
SPEED_WINDOW_STEPS = 10
RAY_STEP_M = 0.002
RAY_MAX_M = 60.0
FADE_WINDOW_S = 1.0
FADE_RATIO = 0.1
FLOWN_FRACTION = 0.5
GYRO_PER_STEP = 2
R9_BOUND_CYCLES = 1_000_000


def surface_distance_m(o: Obstacle, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    """Distance from base_link to the obstacle's surface (0 inside)."""
    dx, dy = x - o.x_m, y - o.y_m
    if o.shape == "pole":
        return np.maximum(np.hypot(dx, dy) - o.diameter_m / 2, 0.0)
    ox = np.maximum(np.abs(dx) - BOX_DEPTH_M / 2, 0.0)
    oy = np.maximum(np.abs(dy) - BOX_WIDTH_M / 2, 0.0)
    return np.hypot(ox, oy)


def nearest_surface_m(s: Scenario, x: np.ndarray, y: np.ndarray) -> np.ndarray:
    if not s.obstacles:
        return np.full(np.shape(x), np.inf)
    return np.min([surface_distance_m(o, x, y) for o in s.obstacles], axis=0)


def distance_to_contact_m(s: Scenario, p: np.ndarray, direction: np.ndarray) -> float | None:
    """How far along a straight line from p the footprint first touches an obstacle."""
    d = np.arange(0.0, RAY_MAX_M, RAY_STEP_M)
    pts = p[None, :] + d[:, None] * direction[None, :]
    touch = np.flatnonzero(nearest_surface_m(s, pts[:, 0], pts[:, 1]) < X3_FOOTPRINT_RADIUS_M)
    return float(d[touch[0]]) if touch.size else None


@dataclass
class RunScore:
    name: str
    scene: str
    expected: str
    detector: str
    collision_course: bool
    flew: bool
    brake_s: float | None
    fault_brake: bool
    speed_mps: float | None
    lead_s: float | None
    required_s: float | None
    hit: bool | None
    false_actions: int
    scored_min: float
    min_clearance_m: float
    collision: bool
    stop_s: float | None
    stop_distance_m: float | None
    stop_clearance_m: float | None
    faded: bool | None
    stayed_stopped: bool | None
    stopped_for_s: float | None
    moved_after_stop_m: float | None
    rate_before_evps: float | None
    rate_end_evps: float | None
    fault_s: float | None
    fault_to_brake_s: float | None
    r9_latency_cycles: int | None
    lost_batches: int
    irregular_gyro_steps: int
    dropped: int
    wall_s: float
    step_retries: int


def score(run_dir: Path) -> RunScore:
    meta = json.loads((run_dir / "meta.json").read_text())
    s = load(REPO_ROOT / meta["config"])
    r = np.load(run_dir / "run.npz")
    t = (r["t_ns"] - meta["run_start_ns"]) / NS_PER_S
    x, y = r["x_m"], r["y_m"]
    act = r["action"].astype(int)
    n = SPEED_WINDOW_STEPS
    speed = np.full(t.size, np.nan)
    speed[n:] = np.hypot(x[n:] - x[:-n], y[n:] - y[:-n]) / (t[n:] - t[:-n])
    fault_flag = r["cam_timeout"].astype(bool) | r["gyro_timeout"].astype(bool)
    # A run where the setpoints never reached the drone says nothing about the
    # detector; it must not count as a miss, or as flight without a false action.
    flew = bool(np.nanmax(speed) >= FLOWN_FRACTION * s.speed_mps)

    # A hold after the scenario (sim.closed_loop --hold-s) only counts for
    # contact and for staying stopped; alarms are judged in the scenario.
    scenario_end_s = (meta.get("scenario_end_ns", meta["run_end_ns"]) - meta["run_start_ns"]) / NS_PER_S
    onsets = np.flatnonzero((act == ACT_BRAKE) & (np.r_[ACT_BRAKE, act[:-1]] == ACT_CRUISE) & (t <= scenario_end_s))
    first = int(onsets[0]) if onsets.size else None
    fault_brake = first is not None and bool(fault_flag[first])
    alarm_onsets = [i for i in onsets if not fault_flag[i]]

    fault_s = None if s.fault is None else (meta["cam_stop_ns"] if meta["cam_stop_ns"] >= 0 else meta["gyro_stop_ns"])
    fault_s = None if fault_s is None else (fault_s - meta["run_start_ns"]) / NS_PER_S
    end_s = scenario_end_s if fault_s is None else fault_s

    clearance = nearest_surface_m(s, x, y) - X3_FOOTPRINT_RADIUS_M
    min_clear = float(clearance.min())
    course = s.on_collision_course()

    lead = required = v = None
    hit = None
    false_actions = 0
    if course:
        hit = False
        # A brake in the first SPEED_WINDOW_STEPS has no speed yet: unscored, so a miss.
        if alarm_onsets and alarm_onsets[0] >= n:
            i = alarm_onsets[0]
            v = float(speed[i])
            heading = np.array([x[i] - x[i - n], y[i] - y[i - n]])
            heading /= np.linalg.norm(heading)
            dist = distance_to_contact_m(s, np.array([x[i], y[i]]), heading)
            if dist is not None and v > 0:
                lead = dist / v
                required = required_lead_s(v)
                early = lead > EARLY_WINDOW_S
                false_actions = int(early)
                hit = (not early) and lead >= required
        scored_min = 0.0
    else:
        false_actions = sum(1 for i in alarm_onsets if t[i] < end_s)
        # Minutes of flight that could still make a false action: while the
        # command is CRUISE. After a brake the latch holds, so hover time
        # would only dilute the rate.
        step_s = float(t[1] - t[0])
        scored_min = float(np.count_nonzero((act == ACT_CRUISE) & (t <= end_s))) * step_s / 60

    stop_s = stop_dist = stayed = stopped_for = moved = faded = None
    rate_before = rate_end = None
    if first is not None:
        steps = round(FADE_WINDOW_S / (t[1] - t[0]))
        ev = r["plugin_events"].astype(float)
        if first >= steps:
            rate_before = float(ev[first - steps:first].sum() / FADE_WINDOW_S)
        rate_end = float(ev[-steps:].sum() / FADE_WINDOW_S)
        # Events faded: the last second has under FADE_RATIO of the event rate
        # before the brake, and no alarm, so only the latch keeps BRAKE.
        faded = bool(rate_before is not None and rate_end < FADE_RATIO * rate_before
                     and not r["alarm"][-steps:].any())
        after = np.flatnonzero((np.arange(t.size) > first) & (speed < STOPPED_MPS))
        if after.size:
            k = int(after[0])
            stop_s = float(t[k])
            stop_dist = float(nearest_surface_m(s, x[k:k + 1], y[k:k + 1])[0]) if s.obstacles else None
            moved = float(np.hypot(x[k:] - x[k], y[k:] - y[k]).max())
            stopped_for = float(t[-1] - t[k])
            stayed = bool(np.all(act[k:] == ACT_BRAKE) and moved < STAY_RADIUS_M and stopped_for >= STAY_MIN_S
                          and faded)

    # Gyro samples that missed their step land in the next tick; count the
    # steps that did not get exactly two while the gyro was running.
    gyro_stop_s = (meta["gyro_stop_ns"] - meta["run_start_ns"]) / NS_PER_S if meta["gyro_stop_ns"] >= 0 else np.inf
    live = (np.arange(t.size) > 0) & (t <= gyro_stop_s)
    irregular_gyro = int(np.count_nonzero(live & (r["gyro_samples"] != GYRO_PER_STEP))) if "gyro_samples" in r else 0

    fault_to_brake = r9 = None
    if fault_s is not None:
        braked = np.flatnonzero((t >= fault_s) & (act == ACT_BRAKE) & fault_flag)
        if braked.size:
            fault_to_brake = float(t[braked[0]] - fault_s)
            lat = r["cmd_latency_cycles"][braked[0]]
            r9 = int(lat) if lat >= 0 else None

    return RunScore(
        name=run_dir.name, scene=s.scene, expected=s.expected(), detector=meta["detector"],
        collision_course=course, flew=flew, brake_s=None if first is None else float(t[first]), fault_brake=fault_brake,
        speed_mps=v, lead_s=lead, required_s=required, hit=hit, false_actions=false_actions,
        scored_min=scored_min, min_clearance_m=min_clear, collision=min_clear < 0, stop_s=stop_s,
        stop_distance_m=stop_dist,
        stop_clearance_m=None if stop_dist is None else stop_dist - X3_FOOTPRINT_RADIUS_M, faded=faded,
        stayed_stopped=stayed, stopped_for_s=stopped_for, moved_after_stop_m=moved,
        rate_before_evps=rate_before, rate_end_evps=rate_end, fault_s=fault_s, fault_to_brake_s=fault_to_brake,
        r9_latency_cycles=r9, lost_batches=int(r["batch_lost"].sum()), irregular_gyro_steps=irregular_gyro,
        dropped=int(r["dropped"][-1]), wall_s=float(meta["wall_s"]), step_retries=int(meta.get("step_retries", 0)),
    )


def _f(v, fmt: str) -> str:
    """Format a number, or '-' for none and yes/no for a flag, at the width fmt gives."""
    width = re.match(r">?(\d*)", fmt).group(1)
    if v is None or (isinstance(v, float) and math.isinf(v)):
        return format("-", f">{width}")
    if isinstance(v, (bool, np.bool_)):
        return format("yes" if v else "no", f">{width}")
    return format(v, fmt)


def _pct(k: int, n: int) -> str:
    return f"{k}/{n} ({100 * k / n:.0f}%)" if n else "0/0"


def report(scores: list[RunScore]) -> None:
    print(f"lead margin {LEAD_MARGIN_S} s; d_brake(v) from sim/braking.py; footprint {X3_FOOTPRINT_RADIUS_M} m; "
          f"stopped < {STOPPED_MPS} m/s; faded: last {FADE_WINDOW_S} s has < {FADE_RATIO} x the event rate of the "
          f"{FADE_WINDOW_S} s before the brake and no alarm; stayed stopped: BRAKE held, moved < {STAY_RADIUS_M} m, "
          f">= {STAY_MIN_S} s, faded")
    print("clear m: least footprint-to-surface clearance in the run; stop c m: centre to surface at the stop; "
          "stop f m: footprint to surface at the stop")
    print()
    print(f"{'run':30s} {'det':8s} {'brake s':>7s} {'v m/s':>6s} {'lead s':>6s} {'need s':>6s} {'hit':>4s} "
          f"{'false':>5s} {'clear m':>7s} {'coll':>4s} {'stop s':>6s} {'stop c m':>8s} {'stop f m':>8s} "
          f"{'faded':>5s} {'stayed':>6s} {'held s':>6s} {'moved m':>7s} {'ev/s before':>11s} {'ev/s end':>8s} "
          f"{'fault->brake s':>14s} {'R9 cyc':>7s} {'lost':>4s} {'gyro irr':>8s} {'drop':>4s} {'retry':>5s}")
    for r in scores:
        print(f"{r.name:30s} {r.detector:8s} {_f(r.brake_s, '7.3f')} {_f(r.speed_mps, '6.2f')} "
              f"{_f(r.lead_s, '6.2f')} {_f(r.required_s, '6.2f')} {_f(r.hit, '>4')} {r.false_actions:5d} "
              f"{r.min_clearance_m:7.2f} {_f(r.collision, '>4')} {_f(r.stop_s, '6.2f')} "
              f"{_f(r.stop_distance_m, '8.2f')} {_f(r.stop_clearance_m, '8.2f')} {_f(r.faded, '>5')} "
              f"{_f(r.stayed_stopped, '>6')} {_f(r.stopped_for_s, '6.2f')} "
              f"{_f(r.moved_after_stop_m, '7.3f')} {_f(r.rate_before_evps, '11.0f')} {_f(r.rate_end_evps, '8.0f')} "
              f"{_f(r.fault_to_brake_s, '14.3f')} {_f(r.r9_latency_cycles, '7d')} {r.lost_batches:4d} "
              f"{r.irregular_gyro_steps:8d} {r.dropped:4d} {r.step_retries:5d}"
              f"{'' if r.flew else '  INVALID: the drone never reached half its speed'}")
    print()
    for det in sorted({r.detector for r in scores}):
        invalid = [r.name for r in scores if r.detector == det and not r.flew]
        rs = [r for r in scores if r.detector == det and r.flew]
        print(f"== {det}")
        if invalid:
            print(f"left out, setpoints never reached the drone (fly again): {', '.join(invalid)}")
        s1 = [r for r in rs if r.scene == "S1"]
        if s1:
            hits = sum(bool(r.hit) for r in s1)
            leads = [r.lead_s for r in s1 if r.lead_s is not None]
            print(f"S1 (R1): hits {_pct(hits, len(s1))}; collisions {_pct(sum(r.collision for r in s1), len(s1))}; "
                  f"lead min {_f(min(leads) if leads else None, '.2f')} s; "
                  f"stayed stopped {_pct(sum(bool(r.stayed_stopped) for r in s1), len(s1))}; "
                  f"least footprint clearance at the stop "
                  f"{_f(min((r.stop_clearance_m for r in s1 if r.stop_clearance_m is not None), default=None), '.2f')} m")
        for scene in ("S3", "S4"):
            sx = [r for r in rs if r.scene == scene]
            if sx:
                fa = sum(r.false_actions for r in sx)
                mins = sum(r.scored_min for r in sx)
                print(f"{scene}: false actions {fa} over {mins:.2f} min of cruising ({fa / mins:.2f} per min), "
                      f"runs with a false action {_pct(sum(r.false_actions > 0 for r in sx), len(sx))}, "
                      f"collisions {_pct(sum(r.collision for r in sx), len(sx))}")
        s7 = [r for r in rs if r.scene == "S7"]
        if s7:
            ok = [r for r in s7 if r.r9_latency_cycles is not None and r.r9_latency_cycles <= R9_BOUND_CYCLES]
            lat = [r.r9_latency_cycles for r in s7 if r.r9_latency_cycles is not None]
            print(f"S7 (R9): BRAKE within {R9_BOUND_CYCLES} cycles of the last sample {_pct(len(ok), len(s7))}, "
                  f"max {_f(max(lat) if lat else None, 'd')} cycles; false actions before the fault "
                  f"{sum(r.false_actions for r in s7)}; stayed stopped {_pct(sum(bool(r.stayed_stopped) for r in s7), len(s7))}")
        print(f"lost event batches {sum(r.lost_batches for r in rs)}, steps with irregular gyro samples "
              f"{sum(r.irregular_gyro_steps for r in rs)}, dropped events {sum(r.dropped for r in rs)}, "
              f"step retries {sum(r.step_retries for r in rs)}, runs {len(rs)}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", type=Path, nargs="+")
    args = parser.parse_args(argv)
    scores = [score(p) for p in sorted(args.runs, key=lambda p: (p.parent.name, p.name))]
    report(scores)
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""Open-loop comparison of two fixes for the early S1 alarms (decision 41), on dev recordings.

Usage: python -m model.variants build/r1/recordings/* sim/recordings/s[24567]_*

For each recording the fixed model runs with the closed loop's configuration,
then counts again under each variant: the lever-arm minimum (an axis term
counts only where |centred| >= C half pixels) and a per-pixel refractory (an
event counts only when its own pixel's previous filtered event is more than R
map units old), each at count thresholds 40, 35 and 30. The first alarm onset
is scored as R1 does in closed loop: earlier than 3 s before contact is early
(decision 30); otherwise a hit when the lead reaches d_brake(v)/v + 0.3 s with
the measured table (sim/braking.py) at the speed flown 1.1 to 1.6 s before
contact. Runs with no contact count any alarm as a false-action run.
Scoring reads ground truth; the variants themselves do not.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np

from model.dataset import load_dev
from model.fixed import centred, map_units
from model.fixed_model import AXIS_NEIGHBOURS, neighbour_age, run
from model.float_model import window_sum
from model.neighbours import PriorLookup
from model.score import EARLY_WINDOW_S
from sim.braking import required_lead_s
from sim.closed_loop import rtl_config
from sim.recording import load

US_PER_S = 1_000_000
LEVERS = (0, 2, 3, 4, 5, 6, 7)
REFRACTORY = (0, 4)
THRESHOLDS = (40, 35, 30)
SPEED_SPAN_S = (1.6, 1.1)
COLLISION_SCENES = ("S1", "S2", "S5")


def flown_speed(path: Path, contact_s: float) -> float:
    rec = load(path)
    t = (rec.truth_t_ns - int(rec.meta["run_start_ns"])) / 1e9
    a, b = np.searchsorted(t, contact_s - SPEED_SPAN_S[0]), np.searchsorted(t, contact_s - SPEED_SPAN_S[1])
    d = rec.truth_pos_enu_m[b, :2] - rec.truth_pos_enu_m[a, :2]
    return float(np.hypot(*d) / (t[b] - t[a]))


def first_alarms(path: Path) -> tuple[str, float | None, float | None, dict]:
    inp, truth = load_dev(path)
    c = replace(rtl_config(), lever_min=0)
    _, tr = run(inp, c)
    units = map_units(inp.t_rel_us + inp.t0_us)[tr.keep]
    x, y = inp.x[tr.keep], inp.y[tr.keep]
    ts = PriorLookup(x, y)
    left, right, up, down = (neighbour_age(ts, units, dx, dy) for dx, dy in AXIS_NEIGHBOURS)
    own = neighbour_age(ts, units, 0, 0)
    gx = np.where(np.minimum(left, right) <= c.age_max, np.where(left <= right, left, -right), 0)
    gy = np.where(np.minimum(up, down) <= c.age_max, np.where(up <= down, up, -down), 0)
    cx, cy = centred(x), centred(y)
    hb = inp.hb_rel_us
    n = hb.size
    inside = tr.tick < n
    roi = (y < c.roi_row_max) & (x >= c.roi_col_min) & (x <= c.roi_col_max)
    end = truth.end_rel_us if truth.fault_rel_us is None else min(truth.end_rel_us, truth.fault_rel_us)
    out = {}
    for lever in LEVERS:
        tau = np.where(np.abs(cx) >= lever, gx * cx, 0) + np.where(np.abs(cy) >= lever, gy * cy, 0)
        looming = (tau >= c.tau_min) & (tau <= c.tau_max)
        for refractory in REFRACTORY:
            m = looming & roi & inside & (own > refractory)
            count = window_sum(np.bincount(tr.tick[m], minlength=n).astype(np.int64), c.window_ticks)
            for th in THRESHOLDS:
                alarm = (count >= th) & ~tr.gate
                on = np.flatnonzero(alarm & ~np.r_[False, alarm[:-1]])
                on = on[hb[on] < end]
                out[(lever, refractory, th)] = hb[on[0]] / US_PER_S if on.size else None
    contact = None if truth.contact_rel_us is None else truth.contact_rel_us / US_PER_S
    speed = None if contact is None else flown_speed(path, contact)
    return truth.scene, contact, speed, out


def report(rows: list[tuple[str, str, float | None, float | None, dict]]) -> None:
    print(f"{'lever C':>7s} {'refr R':>6s} {'thr':>4s} | {'S1 hit':>7s} {'early':>5s} {'short':>5s} "
          f"{'least lead-need s':>17s} | {'S2+S5 hit':>9s} {'early':>5s} | runs without contact that alarm")
    for key in sorted(rows[0][4]):
        s1 = [r for r in rows if r[1] == "S1"]
        hit = early = short = 0
        margins = []
        for _, _, contact, v, res in s1:
            lead = None if res[key] is None else contact - res[key]
            if lead is not None and lead > EARLY_WINDOW_S:
                early += 1
                continue
            m = -np.inf if lead is None else lead - required_lead_s(v)
            margins.append(m)
            hit += m >= 0
            short += m < 0
        other = [r for r in rows if r[1] in COLLISION_SCENES and r[1] != "S1" and r[2] is not None]
        h2 = e2 = 0
        for _, _, contact, v, res in other:
            if res[key] is None:
                continue
            lead = contact - res[key]
            e2 += lead > EARLY_WINDOW_S
            h2 += EARLY_WINDOW_S >= lead >= required_lead_s(v)
        fa = [r[0] for r in rows if r[2] is None and r[4][key] is not None]
        print(f"{key[0]:7d} {key[1]:6d} {key[2]:4d} | {hit:3d}/{len(s1):<3d} {early:5d} {short:5d} "
              f"{min(margins):17.3f} | {h2:4d}/{len(other):<4d} {e2:5d} | {len(fa)} {' '.join(fa)}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("recordings", type=Path, nargs="+")
    args = parser.parse_args(argv)
    rows = []
    for p in args.recordings:
        scene, contact, speed, res = first_alarms(p)
        rows.append((p.name, scene, contact, speed, res))
    print(f"{len(rows)} recordings: " + ", ".join(f"{s} {sum(r[1] == s for r in rows)}"
                                                  for s in sorted({r[1] for r in rows})))
    print("C in half pixels (7 = 3.5 px, decision 41); R in 32 us map units; first alarm per run\n")
    report(rows)
    return 0


if __name__ == "__main__":
    sys.exit(main())

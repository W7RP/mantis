"""Lead times of closed-loop S1 runs against R1, and where one run's lead went.

Analysis only (reads ground truth through sim.score_closed_loop).

Usage (after `source scripts/sim_env.sh`):
    python -m sim.lead_budget sim/runs/hold/rtl/s1_*/ --png results/phase-5/r1/leads.png
    python -m sim.lead_budget sim/runs/hold/rtl/s1_pole40_v40_1123 --timeline

The table gives each run's lead, the R1 line d_brake(v)/v + 0.3 s and the
3 s cap of decision 30. --timeline walks one run step by step: the lead the
drone would have had if it braked at that step, the true time to contact of
the camera (the most a detector capped at tau_max can see), the detector's
count and gate, and the step whose decision became the brake. run.npz row k
holds the decision of the tick closed at row k - 1 (the bridge takes the
decision after the step's last cycle), so a brake flies 2 ms after its tick.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from sim.braking import required_lead_s
from sim.closed_loop import rtl_config
from sim.score_closed_loop import (
    ACT_BRAKE,
    EARLY_WINDOW_S,
    NS_PER_S,
    SPEED_WINDOW_STEPS,
    distance_to_contact_m,
    score,
)
from sim.scenario_config import load
from sim.world_builder import CAMERA_X_OFFSET_M
from sim.x3_size import X3_FOOTPRINT_RADIUS_M

REPO_ROOT = Path(__file__).resolve().parents[1]
TAU_UNIT_S = 16e-6


def table(runs: list[Path]) -> list[tuple[str, float | None, float | None, bool | None]]:
    out = []
    print(f"{'run':30s} {'lead s':>6s} {'need s':>6s} {'lead-need s':>11s} {'3 s cap-lead s':>14s}  verdict")
    for p in runs:
        s = score(p)
        if s.lead_s is None:
            print(f"{s.name:30s} {'-':>6s}")
            out.append((s.name, None, None, None))
            continue
        verdict = "early (> 3 s)" if s.lead_s > EARLY_WINDOW_S else ("hit" if s.hit else "short")
        print(f"{s.name:30s} {s.lead_s:6.2f} {s.required_s:6.2f} {s.lead_s - s.required_s:11.2f} "
              f"{EARLY_WINDOW_S - s.lead_s:14.2f}  {verdict}")
        out.append((s.name, s.lead_s, s.required_s, s.hit))
    hits = [lead for _, lead, _, hit in out if hit]
    if hits:
        print(f"\nhits {len(hits)}: lead min {min(hits):.2f} s, median {np.median(hits):.2f} s, max {max(hits):.2f} s; "
              f"closest a hit came to the 3 s cap: {EARLY_WINDOW_S - max(hits):.2f} s")
    return out


def plot(rows: list[tuple[str, float | None, float | None, bool | None]], png: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    rows = [r for r in rows if r[1] is not None]
    fig, ax = plt.subplots(figsize=(9, 5))
    y = np.arange(len(rows))
    colours = ["tab:green" if hit else ("tab:red" if lead > EARLY_WINDOW_S else "tab:orange")
               for _, lead, _, hit in rows]
    ax.barh(y, [r[1] for r in rows], color=colours)
    ax.scatter([r[2] for r in rows], y, marker="|", s=200, color="k", label="R1 line d_brake(v)/v + 0.3 s")
    ax.axvline(EARLY_WINDOW_S, color="tab:red", ls="--", lw=0.8, label="3 s cap (decision 30)")
    ax.set_yticks(y, [r[0] for r in rows], fontsize=7)
    ax.invert_yaxis()
    ax.set_xlabel("lead time at the brake (s)")
    ax.set_title("S1 closed-loop leads: green hit, orange short, red earlier than 3 s", fontsize=9)
    ax.legend(fontsize=8)
    fig.tight_layout()
    png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png, dpi=110)
    plt.close(fig)


def timeline(run_dir: Path, before_s: float) -> None:
    meta = json.loads((run_dir / "meta.json").read_text())
    s = load(REPO_ROOT / meta["config"])
    r = np.load(run_dir / "run.npz")
    c = rtl_config()
    t = (r["t_ns"] - meta["run_start_ns"]) / NS_PER_S
    x, y = r["x_m"], r["y_m"]
    act = r["action"].astype(int)
    brake = int(np.flatnonzero(act == ACT_BRAKE)[0])
    n = SPEED_WINDOW_STEPS
    pole_x = min(o.x_m - o.diameter_m / 2 for o in s.obstacles)

    def lead_at(i: int) -> tuple[float | None, float]:
        step = np.array([x[i] - x[i - n], y[i] - y[i - n]])
        v = float(np.linalg.norm(step) / (t[i] - t[i - n]))
        dist = distance_to_contact_m(s, np.array([x[i], y[i]]), step / np.linalg.norm(step))
        return (None if dist is None else dist / v), v

    lead_b, v = lead_at(brake)
    need = required_lead_s(v)
    gate_on = np.flatnonzero(r["gate"][:brake])
    print(f"{run_dir.name}: brake flown at {t[brake]:.3f} s, speed {v:.2f} m/s, lead {lead_b:.3f} s, "
          f"needed {need:.3f} s ({lead_b - need:+.3f} s)")
    print(f"last gated decision before the brake at {t[gate_on[-1]]:.3f} s; gate_hold_ticks {c.gate_hold_ticks}"
          if gate_on.size else "gate never on before the brake")
    print(f"camera ahead of base_link {CAMERA_X_OFFSET_M} m, footprint radius {X3_FOOTPRINT_RADIUS_M} m: footprint "
          f"contact comes {(X3_FOOTPRINT_RADIUS_M - CAMERA_X_OFFSET_M) / v:.3f} s before the camera's own contact")
    print(f"tau_max {c.tau_max * TAU_UNIT_S:.2f} s, window {c.window_ticks} ticks, threshold {c.count_threshold}")
    print(" row  t s     lead s  camera TTC s  count  gate  action")
    first = int(np.searchsorted(t, t[brake] - before_s))
    for i in range(max(first, n), brake + 2):
        lead, vi = lead_at(i)
        cam_ttc = (pole_x - (x[i] + CAMERA_X_OFFSET_M)) / vi
        print(f"{i:5d} {t[i]:6.3f} {lead:8.3f} {cam_ttc:11.3f} {int(r['count'][i]):6d} {int(r['gate'][i]):5d} "
              f"{'BRAKE' if act[i] == ACT_BRAKE else 'cruise'}")
    leads = {i: lead_at(i)[0] for i in range(max(first, n), brake)}
    late = [i for i, lead in leads.items() if lead is not None and lead >= need]
    if late:
        print(f"last row a brake would still have met R1: {t[late[-1]]:.3f} s (its decision's tick closed "
              f"{t[late[-1] - 1]:.3f} s)")
    reach = np.flatnonzero(r["count"][:brake] >= c.count_threshold - 1)
    print(f"rows with count >= {c.count_threshold - 1} before the brake: "
          f"{', '.join(f'{t[i]:.3f}' for i in reach[-10:]) or 'none'}")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", type=Path, nargs="+")
    parser.add_argument("--png", type=Path)
    parser.add_argument("--timeline", action="store_true", help="step-by-step budget of each run")
    parser.add_argument("--before-s", type=float, default=0.25, help="how far before the brake the timeline starts")
    args = parser.parse_args(argv)
    if args.timeline:
        for p in args.runs:
            timeline(p, args.before_s)
            print()
        return 0
    rows = table(sorted(args.runs))
    if args.png is not None:
        plot(rows, args.png)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Grid search of each detector's thresholds on the dev recordings.

Prints the best settings of each detector and how many settings tie with the
best, which shows how sensitive the choice is. Usage: python -m model.sweep
"""

from __future__ import annotations

import itertools

import numpy as np

from model.evaluate import Run, Summary, load_runs, summarise
from model.float_model import (
    BaselineParams,
    RateGrowthParams,
    Roi,
    TtcParams,
    baseline,
    rate_growth,
    ttc_surface,
)
from model.params import BASELINE, FRONT_END, RATE_GROWTH, TTC

TOP = 5

BASELINE_GRID = [
    BaselineParams(w, r)
    for w, r in itertools.product((5, 10, 25), (0.2e6, 0.3e6, 0.5e6, 0.8e6, 1.0e6, 1.5e6, 2e6, 3e6))
]
RATE_GROWTH_GRID = [
    RateGrowthParams(Roi(hw, 68), ft, st, ratio, floor)
    for hw, ft, st, ratio, floor in itertools.product(
        (2, 4, 6, 8, 16, 24), (10, 25, 50), (100, 250), (1.1, 1.25, 1.5, 2.0, 3.0),
        (1e3, 2e3, 5e3, 1e4, 2e4, 5e4, 1e5),
    )
]
TTC_GRID = [
    TtcParams(Roi(hw, 68), age, 0.1, tau_max, w, count)
    for hw, age, tau_max, w, count in itertools.product(
        (2, 4, 6, 8, 12, 16), (125_000, 250_000, 500_000, 1_000_000), (1.0, 1.5, 2.0), (10, 25),
        (10, 20, 40, 80, 160),
    )
]


def _line(s: Summary) -> str:
    return (
        f"S1 {s.hit_text('S1'):>5} S2 {s.hit_text('S2'):>5} S5 {s.hit_text('S5'):>5} S6 {s.hit_text('S6'):>5}"
        f"  false {s.false_actions:3d}  side {s.side_ok}/{s.side_runs}"
    )


def sweep(name: str, runs: list[Run], grid: list, decide, chosen) -> None:
    results = [(summarise(runs, lambda r, p=p: decide(r.features, p)), p) for p in grid]
    results.sort(key=lambda sp: sp[0].key(), reverse=True)
    best = results[0][0].key()[:3]
    ties = sum(1 for s, _ in results if s.key()[:3] == best)
    print(f"{name}: {len(grid)} settings, {ties} tie with the best on false actions and hits")
    for s, p in results[:TOP]:
        print(f"  {_line(s)}  {p}")
    rank = next(i for i, (_, p) in enumerate(results) if p == chosen)
    tied = results[rank][0].key()[:3] == best
    print(f"  chosen (model/params.py): rank {rank + 1}, {'ties with' if tied else 'below'} the best")
    print(f"  {_line(results[rank][0])}  {chosen}")
    print()


def gyro_levels(runs: list[Run]) -> None:
    """Peak gyro rate per axis in the first 2 s (take-off to cruise) and after, for the gate threshold."""
    print("peak |gyro| per optical axis (x, y, z) in rad/s: first 2 s of the run, then the rest")
    for r in runs:
        rel = (r.inputs.gyro_t_us.astype(np.int64) - r.inputs.t0_us) % (2**32)
        w = np.abs(r.inputs.gyro_q4_12.astype(np.float64)) / 4096
        early, late = w[rel < 2_000_000], w[rel >= 2_000_000]
        fmt = lambda a: " ".join(f"{v:4.2f}" for v in a.max(axis=0)) if a.size else "n/a"  # noqa: E731
        print(f"  {r.inputs.name:30s} {fmt(early)}  |  {fmt(late)}")
    print()


def main() -> int:
    runs = load_runs(FRONT_END)
    print(f"front end: {FRONT_END}")
    print(f"dev recordings: {len(runs)}")
    print()
    gyro_levels(runs)
    sweep("baseline", runs, BASELINE_GRID, baseline, BASELINE)
    sweep("rate growth", runs, RATE_GROWTH_GRID, rate_growth, RATE_GROWTH)
    sweep("time-surface TTC", runs, TTC_GRID, ttc_surface, TTC)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

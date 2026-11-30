"""Comparison of the baseline and both candidates on the dev recordings, and the
fixed-point model of the chosen detector against its floating-point model.

Usage: python -m model.compare
"""

from __future__ import annotations

import dataclasses

import numpy as np

from model.evaluate import Run, Summary, load_runs, summarise
from model.fixed_model import FixedConfig
from model.fixed_model import run as run_fixed
from model.float_model import baseline, rate_growth, ttc_surface
from model.params import BASELINE, FRONT_END, RATE_GROWTH, TTC
from model.score import EARLY_WINDOW_S, required_lead_s


def _no_gate(r: Run):
    return dataclasses.replace(r.features, gate=np.zeros_like(r.features.gate))


def _fmt_lead(s) -> str:
    if not s.collision:
        return f"{'':6s}" + (f" F{s.false_actions}" if s.false_actions else "   ")
    lead = "  -   " if s.lead_s is None else f"{s.lead_s:5.2f}{'*' if s.hit else ' '}"
    return lead + (f" F{s.false_actions}" if s.false_actions else "   ")


def main() -> int:
    runs = load_runs(FRONT_END)
    config = FixedConfig.from_float(FRONT_END, TTC)
    fixed = {r.inputs.name: run_fixed(r.inputs, config) for r in runs}
    detectors: dict[str, Summary] = {
        "baseline (total rate)": summarise(runs, lambda r: baseline(r.features, BASELINE)),
        "A: rate growth": summarise(runs, lambda r: rate_growth(r.features, RATE_GROWTH)),
        # Shows how much of A comes from the growth test rather than its rate floor.
        "A without growth test": summarise(
            runs, lambda r: rate_growth(r.features, dataclasses.replace(RATE_GROWTH, ratio=0.0))
        ),
        "B: time-surface TTC": summarise(runs, lambda r: ttc_surface(r.features, TTC)),
        "B without rotation gate": summarise(runs, lambda r: ttc_surface(_no_gate(r), TTC)),
        "B fixed point": summarise(runs, lambda r: fixed[r.inputs.name][0]),
    }

    print(f"front end: {FRONT_END}")
    print(f"baseline: {BASELINE}")
    print(f"A: {RATE_GROWTH}")
    print(f"B: {TTC}")
    print(f"B fixed: {config}")
    print(f"scoring: required lead = v/(2*2 m/s^2) + 0.3 s; "
          f"alarms more than {EARLY_WINDOW_S} s before contact are false")
    print()

    print("Summary (hits/runs; a hit is an alarm in time with no earlier false action)")
    print(f"{'detector':26s} {'S1':>5} {'S2':>5} {'S2 side':>7} {'S5':>5} {'S6':>5}"
          f" {'false':>5} {'runs w/ false':>13} {'per min':>7}")
    for name, s in detectors.items():
        per_min = s.false_actions / s.scored_min
        print(
            f"{name:26s} {s.hit_text('S1'):>5} {s.hit_text('S2'):>5} {f'{s.side_ok}/{s.side_runs}':>7}"
            f" {s.hit_text('S5'):>5} {s.hit_text('S6'):>5} {s.false_actions:5d} {s.runs_with_false:13d} {per_min:7.2f}"
        )
    print(f"false actions counted over {detectors['B: time-surface TTC'].scored_min:.2f} min of non-collision flight")
    print()

    print("Per run: lead time in s (* = hit), Fn = n false actions, - = no alarm before contact")
    names = list(detectors)
    print(f"{'run':30s} {'expect':14s} {'need':>5}  " + "  ".join(f"{n[:9]:>9}" for n in names))
    for i, r in enumerate(runs):
        need = f"{required_lead_s(r.truth.speed_mps):5.2f}" if r.truth.contact_rel_us is not None else "     "
        cells = "  ".join(f"{_fmt_lead(detectors[n].scores[i]):>9}" for n in names)
        print(f"{r.inputs.name:30s} {r.truth.expected:14s} {need}  {cells}")
    print()

    print("Fixed point against floating point (detector B)")
    print(f"{'run':30s} {'events kept fixed/float':>24} {'alarm ticks float':>17}"
          f" {'fixed':>6} {'differ':>6} {'first alarm shift ms':>20} {'kept diff %':>11}")
    totals = np.zeros(3, np.int64)
    for r in runs:
        float_d = ttc_surface(r.features, TTC)
        fixed_d, trace = fixed[r.inputs.name]
        float_keep = r.features.x.size
        fixed_keep = int(np.count_nonzero(trace.keep & (r.inputs.t_rel_us <= r.features.hb_rel_us[-1])))
        differ = int(np.count_nonzero(float_d.alarm != fixed_d.alarm))
        totals += (np.count_nonzero(float_d.alarm), np.count_nonzero(fixed_d.alarm), differ)
        fa, xa = np.flatnonzero(float_d.alarm), np.flatnonzero(fixed_d.alarm)
        shift = "both none" if fa.size == 0 and xa.size == 0 else (
            "one none" if fa.size == 0 or xa.size == 0 else f"{(xa[0] - fa[0]) * 2:+d}"
        )
        agree = f"{fixed_keep}/{float_keep}"
        print(f"{r.inputs.name:30s} {agree:>24} {np.count_nonzero(float_d.alarm):17d}"
              f" {np.count_nonzero(fixed_d.alarm):6d} {differ:6d} {shift:>20}"
              f" {100 * (fixed_keep - float_keep) / float_keep:+11.3f}")
    print(f"{'all':30s} {'':24s} {totals[0]:17d} {totals[1]:6d} {totals[2]:6d}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

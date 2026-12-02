"""Parameters chosen for each detector from the dev sweep (results/phase-3/sweep.txt)."""

from __future__ import annotations

from model.float_model import BaselineParams, FrontEnd, RateGrowthParams, Roi, TtcParams

FRONT_END = FrontEnd(filter_window_us=5000, gate_radps=0.1, gate_hold_ticks=25)
# The baseline never makes a hit at any swept setting; this one has no false actions.
BASELINE = BaselineParams(window_ticks=10, rate_threshold_evps=1.0e6)
RATE_GROWTH = RateGrowthParams(roi=Roi(6, 68), fast_ticks=25, slow_ticks=100, ratio=1.5, floor_evps=5.0e3)
# lever_min_px (decision 41): an axis term closer than 3.5 px to the centre is
# at most age_max x offset < 0.875 s, under the least lead R1 needs (0.87 s at
# 1.38 m/s), so it cannot stand for a time to contact the alarm is for.
TTC = TtcParams(
    roi=Roi(8, 68), age_max_us=250_000, tau_min_s=0.1, tau_max_s=1.5, window_ticks=10, count_threshold=40,
    lever_min_px=3.5,
)

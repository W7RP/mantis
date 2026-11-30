"""Parameters chosen for each detector from the dev sweep (results/phase-3/sweep.txt)."""

from __future__ import annotations

from model.float_model import BaselineParams, FrontEnd, RateGrowthParams, Roi, TtcParams

FRONT_END = FrontEnd(filter_window_us=5000, gate_radps=0.1, gate_hold_ticks=25)
# The baseline never makes a hit at any swept setting; this one has no false actions.
BASELINE = BaselineParams(window_ticks=10, rate_threshold_evps=1.0e6)
RATE_GROWTH = RateGrowthParams(roi=Roi(16, 68), fast_ticks=10, slow_ticks=100, ratio=2.0, floor_evps=2.0e4)
TTC = TtcParams(roi=Roi(8, 68), age_max_us=250_000, tau_min_s=0.1, tau_max_s=1.5, window_ticks=10, count_threshold=40)

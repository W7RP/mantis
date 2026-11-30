"""Open-loop scoring of detector decisions against ground truth.

The only model code that judges decisions against Truth; the comparison
scripts read it only to label their tables. The recordings were flown without
braking, so on a collision course the drone really reaches the obstacle and
the contact time is the impact time of docs/VERIFICATION.md.

Rules (stated in results/phase-3/gate.md):
- Required lead time is d_brake(v)/v + 0.3 s (R1). d_brake is measured only in
  Phase 5, so until then it is the constant-deceleration value v^2 / (2 a) with
  the controller's 2 m/s^2 limit.
- On a collision course an alarm counts toward lead time only inside the last
  EARLY_WINDOW_S before contact. Any alarm before that window is a false
  action, and the run is then not a hit, because in closed loop that alarm
  would already have stopped the drone.
- With no collision course, every alarm onset is a false action, counted up
  to the end of the run, or up to the fault in S7.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from model.dataset import Truth
from model.float_model import SIDE_LEFT, SIDE_NONE, SIDE_RIGHT, Decisions
from sim.scenario_config import ACCEL_LIMIT_MPS2

LEAD_MARGIN_S = 0.3
EARLY_WINDOW_S = 3.0
US_PER_S = 1_000_000
SIDE_NAMES = {SIDE_NONE: "none", SIDE_LEFT: "left", SIDE_RIGHT: "right"}


def required_lead_s(speed_mps: float) -> float:
    return speed_mps / (2 * ACCEL_LIMIT_MPS2) + LEAD_MARGIN_S


@dataclass(frozen=True)
class RunScore:
    collision: bool
    hit: bool
    lead_s: float | None
    required_s: float | None
    false_actions: int
    scored_min: float
    side: str | None
    side_ok: bool | None


def _onsets(alarm: np.ndarray) -> np.ndarray:
    return np.flatnonzero(alarm & ~np.r_[False, alarm[:-1]])


def score_run(d: Decisions, hb_rel_us: np.ndarray, truth: Truth) -> RunScore:
    onsets = _onsets(d.alarm)
    if truth.contact_rel_us is None:
        end = truth.end_rel_us if truth.fault_rel_us is None else min(truth.end_rel_us, truth.fault_rel_us)
        false = int(np.count_nonzero(hb_rel_us[onsets] < end))
        return RunScore(False, False, None, None, false, end / US_PER_S / 60, None, None)

    contact = truth.contact_rel_us
    window_start = contact - EARLY_WINDOW_S * US_PER_S
    false = int(np.count_nonzero(hb_rel_us[onsets] < window_start))
    in_window = np.flatnonzero(d.alarm & (hb_rel_us >= window_start) & (hb_rel_us < contact))
    required = required_lead_s(truth.speed_mps)
    lead = side = side_ok = None
    if in_window.size:
        first = in_window[0]
        lead = (contact - hb_rel_us[first]) / US_PER_S
        side = SIDE_NAMES[int(d.side[first])]
        if truth.dodge_side is not None:
            side_ok = side == truth.dodge_side
    hit = false == 0 and lead is not None and lead >= required
    return RunScore(True, hit, lead, required, false, max(window_start, 0) / US_PER_S / 60, side, side_ok)

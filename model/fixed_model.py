"""Bit-accurate integer model of the chosen detector (time-surface time to contact).

This is the reference the Phase 4 RTL must match exactly. It mirrors the RTL
structure: the noise filter keeps its own map of every event, and the
detector keeps a second map of the events that passed the filter. Formats are
in model.fixed. Events are taken in arrival order.

Tick rule (decision 32): an event or gyro sample with time t belongs to tick k
when hb_t[k-1] < t <= hb_t[k], so one stamped exactly at a heartbeat counts in
the tick that heartbeat closes. Samples after the last heartbeat belong to no
tick. The RTL has no heartbeat time and counts by arrival instead: a sample
belongs to the tick of the first heartbeat pulse in or after its cycle. The
two agree because the source sends a batch's samples before its heartbeat.

Map entries read as valid only while younger than STALE_UNITS; model.sweeper
shows how the RTL sweeper makes that exact.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from model.dataset import Inputs
from model.fixed import (
    AGE_INVALID,
    STALE_UNITS,
    centred,
    map_age,
    map_units,
    radps_to_q4_12,
    s_to_ttc_units,
    us_to_map_units,
)
from model.float_model import (
    CENTRE_PX,
    Decisions,
    FrontEnd,
    TtcParams,
    _hold,
    _side,
    window_sum,
)
from model.neighbours import NEIGHBOURS_8, NONE, PriorLookup

AXIS_NEIGHBOURS = ((-1, 0), (1, 0), (0, -1), (0, 1))


@dataclass(frozen=True)
class FixedConfig:
    """Integer thresholds, as they will appear in `cfg_t`."""

    filter_age_max: int
    gate_q4_12: int
    gate_hold_ticks: int
    roi_col_min: int
    roi_col_max: int
    roi_row_max: int
    age_max: int
    tau_min: int
    tau_max: int
    window_ticks: int
    count_threshold: int
    # Half pixels: an axis term counts only where |centred coordinate| >= this (decision 41).
    lever_min: int = 0

    # The RTL holds up to 32 ticks and clamps cfg_t.window_ticks into 1..32
    # (decision 35); the model refuses values it would not reproduce.
    WINDOW_TICKS_MAX = 32

    def __post_init__(self) -> None:
        if not 1 <= self.window_ticks <= self.WINDOW_TICKS_MAX:
            raise ValueError(f"window_ticks {self.window_ticks} outside 1..{self.WINDOW_TICKS_MAX}")

    @classmethod
    def from_float(cls, fe: FrontEnd, p: TtcParams) -> FixedConfig:
        half = p.roi.half_width_px
        return cls(
            filter_age_max=us_to_map_units(fe.filter_window_us),
            gate_q4_12=radps_to_q4_12(fe.gate_radps),
            gate_hold_ticks=fe.gate_hold_ticks,
            roi_col_min=int(np.ceil(CENTRE_PX - half)),
            roi_col_max=int(np.floor(CENTRE_PX + half)),
            roi_row_max=p.roi.row_max,
            age_max=us_to_map_units(p.age_max_us),
            tau_min=s_to_ttc_units(p.tau_min_s),
            tau_max=s_to_ttc_units(p.tau_max_s),
            window_ticks=p.window_ticks,
            count_threshold=p.count_threshold,
            # |x - CENTRE_PX| >= L is |centred(x)| >= 2L, and centred values are integers.
            lever_min=int(np.ceil(2 * p.lever_min_px)),
        )


def neighbour_age(lookup: PriorLookup, units: np.ndarray, dx: int, dy: int) -> np.ndarray:
    """Map age at the neighbour when each event reads it, or AGE_INVALID.

    units are unwrapped map units; the RTL holds only their low 16 bits. An
    entry reads as invalid when it was never written, when it is off the
    sensor, or once the sweeper has cleared it (age STALE_UNITS or more). A
    valid entry is younger than STALE_UNITS, so its 16-bit difference equals
    its true age.
    """
    j = lookup.at_offset(dx, dy)
    stored = units[np.maximum(j, 0)]
    valid = (j != NONE) & (units - stored < STALE_UNITS)
    return np.where(valid, map_age(units, stored), AGE_INVALID)


def gate_ticks(inp: Inputs, hb_order: np.ndarray, c: FixedConfig) -> np.ndarray:
    n = hb_order.size
    g_rel = (inp.gyro_t_us.astype(np.int64) - inp.t0_us) % (2**32)
    fast = np.abs(inp.gyro_q4_12.astype(np.int64)).max(axis=1) > c.gate_q4_12
    tick = np.searchsorted(hb_order, g_rel, side="left")
    gate = np.zeros(n, bool)
    gate[tick[(tick < n) & fast]] = True
    return _hold(gate, c.gate_hold_ticks)


@dataclass(frozen=True)
class FixedTrace:
    """Intermediate values kept for tests and for the RTL comparison."""

    keep: np.ndarray
    # Per kept event; tick == number of ticks for an event after the last heartbeat.
    tick: np.ndarray
    tau: np.ndarray
    looming: np.ndarray
    # Per tick.
    count: np.ndarray
    left: np.ndarray
    right: np.ndarray
    gate: np.ndarray


def run(inp: Inputs, c: FixedConfig) -> tuple[Decisions, FixedTrace]:
    # Arrival order is time order; t_rel only places events between heartbeats.
    t_rel, hb_rel = inp.t_rel_us, inp.hb_rel_us
    units = map_units(t_rel + inp.t0_us)

    lookup = PriorLookup(inp.x, inp.y)
    keep = np.zeros(units.size, bool)
    for dx, dy in NEIGHBOURS_8:
        keep |= neighbour_age(lookup, units, dx, dy) <= c.filter_age_max

    x, y, units_k = inp.x[keep], inp.y[keep], units[keep]
    tick = np.searchsorted(hb_rel, t_rel[keep], side="left")
    ts = PriorLookup(x, y)
    left, right, up, down = (neighbour_age(ts, units_k, dx, dy) for dx, dy in AXIS_NEIGHBOURS)
    gx = np.where(np.minimum(left, right) <= c.age_max, np.where(left <= right, left, -right), 0)
    gy = np.where(np.minimum(up, down) <= c.age_max, np.where(up <= down, up, -down), 0)
    cx, cy = centred(x), centred(y)
    gx = np.where(np.abs(cx) >= c.lever_min, gx, 0)
    gy = np.where(np.abs(cy) >= c.lever_min, gy, 0)
    tau = gx * cx + gy * cy
    looming = (tau >= c.tau_min) & (tau <= c.tau_max)

    n = hb_rel.size
    inside = tick < n
    upper = y < c.roi_row_max
    roi = upper & (x >= c.roi_col_min) & (x <= c.roi_col_max)

    def per_tick(mask: np.ndarray) -> np.ndarray:
        return np.bincount(tick[mask & inside], minlength=n).astype(np.int64)

    count = window_sum(per_tick(looming & roi), c.window_ticks)
    left_n = window_sum(per_tick(looming & upper & (x <= 63)), c.window_ticks)
    right_n = window_sum(per_tick(looming & upper & (x >= 64)), c.window_ticks)
    gate = gate_ticks(inp, hb_rel, c)
    decisions = Decisions(alarm=(count >= c.count_threshold) & ~gate, side=_side(left_n, right_n))
    trace = FixedTrace(
        keep=keep, tick=tick, tau=tau, looming=looming, count=count, left=left_n, right=right_n, gate=gate
    )
    return decisions, trace

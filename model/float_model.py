"""Floating-point detectors: the baseline and two candidates (docs/PHASES.md, Phase 3).

All three share one front end: a noise filter and a rotation gate. They make
one decision per camera heartbeat (2 ms): alarm or not, and which side is
clearer. Image coordinates are pixels with (0, 0) top left; the focus of
expansion is taken as the image centre, since the camera is level and looks
along the flight direction.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from model.dataset import Inputs
from model.neighbours import NEIGHBOURS_8, NONE, SENSOR_PX, PriorLookup

US_PER_S = 1_000_000
Q4_12_SCALE = 4096
CENTRE_PX = (SENSOR_PX - 1) / 2

SIDE_NONE = 0
SIDE_LEFT = 1
SIDE_RIGHT = 2


@dataclass(frozen=True)
class FrontEnd:
    # An event passes when one of its 8 neighbours fired at most this long before it.
    filter_window_us: int = 5000
    # Decisions are blocked while any gyro axis exceeds this rate, and for gate_hold_ticks after.
    gate_radps: float = 0.1
    gate_hold_ticks: int = 25


@dataclass(frozen=True)
class Features:
    """Per-run quantities every detector uses, computed once."""

    n_ticks: int
    hb_rel_us: np.ndarray
    t_us: np.ndarray
    x: np.ndarray
    y: np.ndarray
    tick: np.ndarray
    age_us: np.ndarray
    gate: np.ndarray
    raw_events: int


@dataclass(frozen=True)
class Decisions:
    alarm: np.ndarray
    side: np.ndarray


def noise_filter(t_us: np.ndarray, lookup: PriorLookup, window_us: int) -> np.ndarray:
    """True for events whose 8-neighbourhood saw an event within window_us before them."""
    keep = np.zeros(t_us.size, bool)
    for dx, dy in NEIGHBOURS_8:
        j = lookup.at_offset(dx, dy)
        keep |= (j != NONE) & (t_us - t_us[np.maximum(j, 0)] <= window_us)
    return keep


def neighbour_ages(t_us: np.ndarray, lookup: PriorLookup) -> np.ndarray:
    """Age in us of the last event left, right, above and below each event (inf if none). Shape (n, 4)."""
    out = np.empty((t_us.size, 4))
    for k, (dx, dy) in enumerate(((-1, 0), (1, 0), (0, -1), (0, 1))):
        j = lookup.at_offset(dx, dy)
        out[:, k] = np.where(j == NONE, np.inf, t_us - t_us[np.maximum(j, 0)])
    return out


def rotation_gate(inp: Inputs, hb_rel_us: np.ndarray, fe: FrontEnd) -> np.ndarray:
    """True on ticks where a decision may not be trusted because the camera is rotating."""
    g_rel = (inp.gyro_t_us.astype(np.int64) - inp.t0_us) % (2**32)
    fast = np.abs(inp.gyro_q4_12.astype(np.int64)).max(axis=1) > fe.gate_radps * Q4_12_SCALE
    tick = np.searchsorted(hb_rel_us, g_rel, side="left")
    gate = np.zeros(hb_rel_us.size, bool)
    in_run = tick < hb_rel_us.size
    gate[tick[in_run & fast]] = True
    return _hold(gate, fe.gate_hold_ticks)


def _hold(flags: np.ndarray, ticks: int) -> np.ndarray:
    """Extend every True by `ticks` more ticks."""
    if ticks <= 0:
        return flags
    since = np.cumsum(flags)
    lagged = np.r_[np.zeros(ticks + 1, np.int64), since][: since.size]
    return since - lagged > 0


def features(inp: Inputs, fe: FrontEnd) -> Features:
    t = inp.t_rel_us
    keep = noise_filter(t, PriorLookup(inp.x, inp.y), fe.filter_window_us)
    t, x, y = t[keep], inp.x[keep], inp.y[keep]
    hb = inp.hb_rel_us
    tick = np.searchsorted(hb, t, side="left")
    inside = tick < hb.size
    t, x, y, tick = t[inside], x[inside], y[inside], tick[inside]
    return Features(
        n_ticks=hb.size,
        hb_rel_us=hb,
        t_us=t,
        x=x,
        y=y,
        tick=tick,
        age_us=neighbour_ages(t, PriorLookup(x, y)),
        gate=rotation_gate(inp, hb, fe),
        raw_events=int(inp.t_us.size),
    )


def window_sum(per_tick: np.ndarray, ticks: int) -> np.ndarray:
    """Sum over the current tick and the ticks-1 before it."""
    c = np.cumsum(per_tick, dtype=np.int64)
    return c - np.r_[np.zeros(ticks, np.int64), c][: c.size]


def _per_tick(f: Features, mask: np.ndarray) -> np.ndarray:
    return np.bincount(f.tick[mask], minlength=f.n_ticks).astype(np.int64)


def _side(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    """Dodge toward the side with fewer events; image left is the drone's left."""
    return np.where(left > right, SIDE_RIGHT, np.where(right > left, SIDE_LEFT, SIDE_NONE)).astype(np.int8)


@dataclass(frozen=True)
class BaselineParams:
    window_ticks: int = 10
    rate_threshold_evps: float = 2.0e6


def baseline(f: Features, p: BaselineParams) -> Decisions:
    """Alarm on the total filtered event rate (docs/VERIFICATION.md baseline)."""
    upper = f.y < Roi().row_max
    total = window_sum(_per_tick(f, np.ones(f.x.size, bool)), p.window_ticks)
    rate = total * US_PER_S / (p.window_ticks * 2000)
    left = window_sum(_per_tick(f, upper & (f.x < CENTRE_PX)), p.window_ticks)
    right = window_sum(_per_tick(f, upper & (f.x > CENTRE_PX)), p.window_ticks)
    return Decisions(alarm=(rate >= p.rate_threshold_evps) & ~f.gate, side=_side(left, right))


@dataclass(frozen=True)
class Roi:
    """Corridor ahead of the drone: columns within half_width_px of the centre, rows above row_max."""

    half_width_px: float = 16.0
    row_max: int = 68

    def mask(self, f: Features) -> np.ndarray:
        return (np.abs(f.x - CENTRE_PX) <= self.half_width_px) & (f.y < self.row_max)

    def side_masks(self, f: Features) -> tuple[np.ndarray, np.ndarray]:
        upper = f.y < self.row_max
        return upper & (f.x < CENTRE_PX), upper & (f.x > CENTRE_PX)


@dataclass(frozen=True)
class RateGrowthParams:
    roi: Roi = Roi()
    fast_ticks: int = 25
    slow_ticks: int = 250
    ratio: float = 2.0
    floor_evps: float = 1.0e5


def rate_growth(f: Features, p: RateGrowthParams) -> Decisions:
    """Candidate A: alarm when the corridor's event rate grows fast.

    An approaching object's event rate rises roughly as 1/Z^3, so its log grows
    at 3/TTC per second. The fast window's rate over the slow window's rate
    measures that growth without needing optical flow.
    """
    c = _per_tick(f, p.roi.mask(f))
    fast = window_sum(c, p.fast_ticks) / p.fast_ticks
    slow = window_sum(c, p.slow_ticks) / p.slow_ticks
    floor = p.floor_evps * 2000 / US_PER_S
    alarm = (fast >= floor) & (fast >= p.ratio * slow) & ~f.gate
    lm, rm = p.roi.side_masks(f)
    left = window_sum(_per_tick(f, lm), p.fast_ticks)
    right = window_sum(_per_tick(f, rm), p.fast_ticks)
    return Decisions(alarm=alarm, side=_side(left, right))


@dataclass(frozen=True)
class TtcParams:
    roi: Roi = Roi()
    age_max_us: float = 500_000
    tau_min_s: float = 0.1
    tau_max_s: float = 1.5
    window_ticks: int = 10
    count_threshold: int = 40
    # An axis term counts only at this distance from the centre or more (decision 41).
    lever_min_px: float = 0.0


def time_gradient_us_per_px(age_us: np.ndarray, age_max_us: float) -> tuple[np.ndarray, np.ndarray]:
    """Time-surface gradient (us per pixel) from the newer of the two neighbours on each axis.

    The newer neighbour is the one the edge just left, so its age is the time
    the edge took to cross one pixel. Older than age_max_us counts as no motion
    seen on that axis.
    """
    left, right, up, down = (age_us[:, k] for k in range(4))
    gx = np.where(np.minimum(left, right) <= age_max_us, np.where(left <= right, left, -right), 0.0)
    gy = np.where(np.minimum(up, down) <= age_max_us, np.where(up <= down, up, -down), 0.0)
    return gx, gy


def event_ttc_s(f: Features, age_max_us: float, lever_min_px: float = 0.0) -> np.ndarray:
    """Time to contact seen by each event, assuming pure forward motion: tau = grad(t) . r.

    Under forward translation the flow is r / tau (r from the focus of
    expansion), and the normal flow along the time-surface gradient g has
    magnitude 1/|g|, which gives tau = g . r for any edge direction.
    An axis whose offset is under lever_min_px adds nothing: there a term is
    at most age_max_us * offset, too short to stand for any time to contact
    the alarm needs, so it can only come from motion other than looming.
    """
    gx, gy = time_gradient_us_per_px(f.age_us, age_max_us)
    rx, ry = f.x - CENTRE_PX, f.y - CENTRE_PX
    gx = np.where(np.abs(rx) >= lever_min_px, gx, 0.0)
    gy = np.where(np.abs(ry) >= lever_min_px, gy, 0.0)
    return (gx * rx + gy * ry) / US_PER_S


def ttc_surface(f: Features, p: TtcParams) -> Decisions:
    """Candidate B: alarm when enough corridor events see a short time to contact."""
    tau = event_ttc_s(f, p.age_max_us, p.lever_min_px)
    looming = (tau >= p.tau_min_s) & (tau <= p.tau_max_s)
    count = window_sum(_per_tick(f, looming & p.roi.mask(f)), p.window_ticks)
    lm, rm = p.roi.side_masks(f)
    left = window_sum(_per_tick(f, looming & lm), p.window_ticks)
    right = window_sum(_per_tick(f, looming & rm), p.window_ticks)
    return Decisions(alarm=(count >= p.count_threshold) & ~f.gate, side=_side(left, right))

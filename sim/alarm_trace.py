"""Trace the events behind the first alarm of the fixed-point detector.

Analysis only: it reads ground truth (pose, frames, contact) to say where the
events that made an alarm lie relative to the obstacle. Nothing here feeds the
detector or the controller.

Usage (after `source scripts/sim_env.sh`):
    python -m sim.alarm_trace build/r1/recordings/s1_pole30_v20_1105 --png results/phase-5/r1
    python -m sim.alarm_trace build/r1/capture/rtl/s1_pole30_v20_1105 --png results/phase-5/r1
    python -m sim.alarm_trace build/r1/recordings/s1_* --summary
    python -m sim.alarm_trace build/r1/recordings/s1_pole30_v20_1102 --early

A path is either an open-loop recording (sim.record) or a closed-loop run flown
with --capture (sim.closed_loop), which keeps the plugin's events. For a
capture the background noise is drawn again with sim.recording's generator,
not the bridge's, and there is no gyro (the RTL's own gate from run.npz masks
the alarm instead); the model's count is compared tick by tick with the RTL's.
Its pose has no roll or pitch (run.npz keeps x, y, z, yaw), so rows on the pole
mask are approximate.

For each run: run model.fixed_model with the closed loop's configuration, take
the first alarm onset, and list the events counted in its window (looming,
inside the ROI, in the alarm tick or the window_ticks - 1 before it). Each event
is placed against the pole's projection (pose and the camera model of
sim.world_builder), and its time to contact is split into the part from the
horizontal neighbours (gx * cx) and from the vertical ones (gy * cy).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

import numpy as np

from model.dataset import Inputs, load_dev
from model.fixed import MAP_UNIT_US, TTC_UNIT_US, centred, map_units
from model.fixed_model import AXIS_NEIGHBOURS, FixedConfig, FixedTrace, neighbour_age, run
from model.neighbours import PriorLookup
from sim.closed_loop import rtl_config
from sim.recording import (
    EVENT_DTYPE,
    NS_PER_US,
    REPO_ROOT,
    background_events,
    load,
    to_t_us,
)
from sim.scenario_config import Obstacle, Scenario
from sim.scenario_config import load as load_scenario
from sim.world_builder import (
    CAMERA_HFOV_RAD,
    CAMERA_SIZE_PX,
    CAMERA_X_OFFSET_M,
    OBSTACLE_HEIGHT_M,
    WALL_DISTANCE_M,
    WALL_HEIGHT_M,
    WALL_THICKNESS_M,
)

US_PER_S = 1_000_000
NS_PER_S = 1_000_000_000
FOCAL_PX = (CAMERA_SIZE_PX / 2) / math.tan(CAMERA_HFOV_RAD / 2)
CENTRE_PX = (CAMERA_SIZE_PX - 1) / 2
# A pixel counts as on the pole when it is within this many pixels of the
# projected silhouette: the projection ignores lens and pixel-centre details.
POLE_TOLERANCE_PX = 1
HORIZON_BAND_PX = 2
SILHOUETTE_ANGLES = 72
SILHOUETTE_HEIGHT_STEP_M = 0.02
# Speed over the 20 ms before an instant, as sim.score_closed_loop measures it.
SPEED_WINDOW_NS = 20_000_000
EARLY_WINDOW_US = 3_000_000

REGIONS = ("pole", "horizon", "wall", "ground", "sky")

Pose = tuple[np.ndarray, np.ndarray]


@dataclass(frozen=True)
class Source:
    """One run as the tracer needs it: detector input plus truth for placing events."""

    name: str
    kind: str
    scenario: Scenario
    inputs: Inputs
    start_ns: int
    pose: Callable[[int], Pose]
    frame: Callable[[int], np.ndarray | None]
    # Lead to footprint contact and speed at an instant (ns), from truth.
    lead_speed: Callable[[int], tuple[float | None, float]]
    rtl_count: np.ndarray | None
    rtl_gate: np.ndarray | None


@dataclass(frozen=True)
class AlarmEvents:
    """The events counted in one alarm's window, with their place in the scene."""

    t_rel_us: np.ndarray
    x: np.ndarray
    y: np.ndarray
    tau_s: np.ndarray
    tau_x_s: np.ndarray
    tau_y_s: np.ndarray
    gx_us: np.ndarray
    gy_us: np.ndarray
    region: np.ndarray

    def pixels(self) -> tuple[int, int]:
        """Distinct pixels, and the most events any one pixel gave."""
        _, n = np.unique(self.y.astype(np.int64) * CAMERA_SIZE_PX + self.x, return_counts=True)
        return int(n.size), int(n.max())


@dataclass(frozen=True)
class AlarmTrace:
    name: str
    kind: str
    tick: int | None
    alarm_rel_us: int | None
    lead_s: float | None
    camera_ttc_s: float | None
    speed_mps: float | None
    count: np.ndarray
    gate: np.ndarray
    hb_rel_us: np.ndarray
    events: AlarmEvents | None
    pole_mask: np.ndarray | None
    horizon_row: float | None
    frame: np.ndarray | None
    alarm_onsets_rel_us: np.ndarray
    contact_rel_us: int | None
    rtl_match: str | None


def quat_to_matrix(q_wxyz: np.ndarray) -> np.ndarray:
    w, x, y, z = q_wxyz / np.linalg.norm(q_wxyz)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def yaw_matrix(yaw: float) -> np.ndarray:
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def project(points_world: np.ndarray, pos: np.ndarray, rot: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Pixel column, row and forward depth of world points seen by the event camera."""
    body = (points_world - pos) @ rot
    fwd = body[:, 0] - CAMERA_X_OFFSET_M
    col = CENTRE_PX - FOCAL_PX * body[:, 1] / fwd
    row = CENTRE_PX - FOCAL_PX * body[:, 2] / fwd
    return col, row, fwd


def pole_mask(o: Obstacle, pos: np.ndarray, rot: np.ndarray) -> np.ndarray:
    """Pixels covered by a pole's silhouette, grown by POLE_TOLERANCE_PX."""
    a = np.linspace(0, 2 * np.pi, SILHOUETTE_ANGLES, endpoint=False)
    z = np.arange(0.0, OBSTACLE_HEIGHT_M + 1e-9, SILHOUETTE_HEIGHT_STEP_M)
    r = o.diameter_m / 2
    pts = np.stack([
        np.repeat(o.x_m + r * np.cos(a)[None, :], z.size, 0).ravel(),
        np.repeat(o.y_m + r * np.sin(a)[None, :], z.size, 0).ravel(),
        np.repeat(z[:, None], a.size, 1).ravel(),
    ], axis=1)
    col, row, fwd = project(pts, pos, rot)
    mask = np.zeros((CAMERA_SIZE_PX, CAMERA_SIZE_PX), bool)
    ok = fwd > 0
    rows = np.round(row[ok]).astype(int)
    cols = col[ok]
    for rr in np.unique(rows):
        if not 0 <= rr < CAMERA_SIZE_PX:
            continue
        c = cols[rows == rr]
        lo, hi = int(np.floor(c.min())), int(np.ceil(c.max()))
        mask[rr, max(lo, 0):min(hi, CAMERA_SIZE_PX - 1) + 1] = True
    grown = mask.copy()
    for d in range(1, POLE_TOLERANCE_PX + 1):
        grown[d:, :] |= mask[:-d, :]
        grown[:-d, :] |= mask[d:, :]
        grown[:, d:] |= mask[:, :-d]
        grown[:, :-d] |= mask[:, d:]
    return grown


def wall_rows(pos: np.ndarray, rot: np.ndarray) -> tuple[float, float]:
    """Image rows of the wall's foot (where far ground meets wall) and top, straight ahead."""
    heading = rot[:2, 0] / np.linalg.norm(rot[:2, 0])
    wall_face = WALL_DISTANCE_M - WALL_THICKNESS_M / 2
    # Distance along the heading to the wall face it points at.
    dist = wall_face / max(abs(heading[0]), abs(heading[1]))
    xy = pos[:2] + heading * dist
    pts = np.array([[xy[0], xy[1], 0.0], [xy[0], xy[1], WALL_HEIGHT_M]])
    _, row, _ = project(pts, pos, rot)
    return float(row[0]), float(row[1])


def classify(x: np.ndarray, y: np.ndarray, mask: np.ndarray | None, horizon: float, wall_top: float) -> np.ndarray:
    region = np.where(y < horizon - HORIZON_BAND_PX, "wall", "ground").astype(object)
    region[y < wall_top] = "sky"
    region[np.abs(y - horizon) <= HORIZON_BAND_PX] = "horizon"
    if mask is not None:
        region[mask[y, x]] = "pole"
    return region


def gradients_us(inp: Inputs, keep: np.ndarray, c: FixedConfig) -> tuple[np.ndarray, np.ndarray]:
    """The model's per-event gx, gy (in us per pixel), recomputed as fixed_model.run does."""
    units = map_units(inp.t_rel_us + inp.t0_us)[keep]
    x, y = inp.x[keep], inp.y[keep]
    ts = PriorLookup(x, y)
    left, right, up, down = (neighbour_age(ts, units, dx, dy) for dx, dy in AXIS_NEIGHBOURS)
    gx = np.where(np.minimum(left, right) <= c.age_max, np.where(left <= right, left, -right), 0)
    gy = np.where(np.minimum(up, down) <= c.age_max, np.where(up <= down, up, -down), 0)
    gx = np.where(np.abs(centred(x)) >= c.lever_min, gx, 0)
    gy = np.where(np.abs(centred(y)) >= c.lever_min, gy, 0)
    return gx * MAP_UNIT_US, gy * MAP_UNIT_US


def recording_source(path: Path, with_frames: bool) -> Source:
    inputs, truth = load_dev(path)
    rec = load(path, frames=with_frames)
    s = load_scenario(REPO_ROOT / rec.meta["config"])
    start_ns = int(rec.meta["run_start_ns"])

    def index(t_ns: int) -> int:
        return int(np.clip(np.searchsorted(rec.truth_t_ns, t_ns), 1, rec.truth_t_ns.size - 1))

    def pose(t_ns: int) -> Pose:
        i = index(t_ns)
        return rec.truth_pos_enu_m[i], quat_to_matrix(rec.truth_quat_wxyz[i])

    def frame(t_ns: int) -> np.ndarray | None:
        if rec.frames is None:
            return None
        return rec.frames[int(np.clip(np.searchsorted(rec.frame_t_ns, t_ns), 0, rec.frame_t_ns.size - 1))]

    def lead_speed(t_ns: int) -> tuple[float | None, float]:
        i = index(t_ns)
        j = int(np.searchsorted(rec.truth_t_ns, rec.truth_t_ns[i] - SPEED_WINDOW_NS))
        d = rec.truth_pos_enu_m[i, :2] - rec.truth_pos_enu_m[j, :2]
        speed = float(np.hypot(*d) / ((rec.truth_t_ns[i] - rec.truth_t_ns[j]) / NS_PER_S))
        lead = None
        if truth.contact_rel_us is not None:
            lead = (truth.contact_rel_us - (t_ns - start_ns) // NS_PER_US) / US_PER_S
        return lead, speed

    return Source(path.name, "open loop", s, inputs, start_ns, pose, frame, lead_speed, None, None)


def capture_source(path: Path, with_frames: bool) -> Source:
    from sim.score_closed_loop import distance_to_contact_m

    meta = json.loads((path / "meta.json").read_text())
    s = load_scenario(REPO_ROOT / meta["config"])
    r = np.load(path / "run.npz")
    cap = np.load(path / "capture.npz")
    start_ns = int(meta["run_start_ns"])
    hb_ns = r["t_ns"].astype(np.int64)
    ev = cap["events"]
    if ev.dtype != EVENT_DTYPE:
        ev = ev.astype(EVENT_DTYPE)
    ev = ev[(ev["t_ns"] > start_ns) & (ev["t_ns"] <= hb_ns[-1])]
    noise = background_events(start_ns + 1, int(hb_ns[-1]), s.noise_rate_hz_per_px, int(meta["seed"]))
    merged = np.concatenate([ev, noise])
    merged = merged[np.argsort(merged["t_ns"], kind="stable")]
    inputs = Inputs(
        name=path.name,
        t_us=to_t_us(merged["t_ns"], start_ns, s.t_offset_us),
        x=merged["x"].astype(np.int64),
        y=merged["y"].astype(np.int64),
        pol=merged["pol"].astype(np.int64),
        hb_t_us=to_t_us(hb_ns, start_ns, s.t_offset_us),
        gyro_t_us=np.zeros(0, np.uint32),
        gyro_q4_12=np.zeros((0, 3), np.int16),
        t0_us=s.t_offset_us,
    )
    x, y, z, yaw = r["x_m"], r["y_m"], r["z_m"], r["yaw_rad"]
    n = SPEED_WINDOW_NS // (hb_ns[1] - hb_ns[0])

    def index(t_ns: int) -> int:
        return int(np.clip(np.searchsorted(hb_ns, t_ns), n, hb_ns.size - 1))

    def pose(t_ns: int) -> Pose:
        i = index(t_ns)
        return np.array([x[i], y[i], z[i]]), yaw_matrix(float(yaw[i]))

    def frame(t_ns: int) -> np.ndarray | None:
        if not with_frames:
            return None
        ft = cap["camera_t_ns"]
        return cap["camera"][int(np.clip(np.searchsorted(ft, t_ns), 0, ft.size - 1))]

    def lead_speed(t_ns: int) -> tuple[float | None, float]:
        i = index(t_ns)
        step = np.array([x[i] - x[i - n], y[i] - y[i - n]])
        speed = float(np.linalg.norm(step) / ((hb_ns[i] - hb_ns[i - n]) / NS_PER_S))
        dist = distance_to_contact_m(s, np.array([x[i], y[i]]), step / np.linalg.norm(step))
        return (None if dist is None else dist / speed), speed

    # The decision of the tick a step's heartbeat closes is taken after that
    # step's last cycle, so run.npz shows it one row later.
    return Source(path.name, "closed loop capture", s, inputs, start_ns, pose, frame, lead_speed,
                  r["count"][1:].astype(np.int64), r["gate"][1:].astype(bool))


def source(path: Path, with_frames: bool) -> Source:
    if (path / "capture.npz").exists():
        return capture_source(path, with_frames)
    return recording_source(path, with_frames)


def counted_events(inputs: Inputs, tr: FixedTrace, c: FixedConfig, k: int) -> np.ndarray:
    """Mask over kept events: looming, in the ROI, in tick k or the window before it."""
    keep_idx = np.flatnonzero(tr.keep)
    x, y = inputs.x[keep_idx], inputs.y[keep_idx]
    in_roi = (y < c.roi_row_max) & (x >= c.roi_col_min) & (x <= c.roi_col_max)
    return tr.looming & in_roi & (tr.tick <= k) & (tr.tick > k - c.window_ticks)


def _rtl_match(src: Source, count: np.ndarray) -> str | None:
    if src.rtl_count is None:
        return None
    n = min(src.rtl_count.size, count.size)
    diff = np.abs(src.rtl_count[:n] - count[:n])
    return (f"model count equals the RTL's in {np.count_nonzero(diff == 0)}/{n} ticks, "
            f"max difference {int(diff.max())}")


def trace(path: Path, with_frames: bool = True, early: bool = False) -> AlarmTrace:
    """With early, trace the highest count more than 3 s before contact
    (decision 30's window), alarm or not, instead of the first alarm."""
    src = source(path, with_frames)
    c = rtl_config()
    inp = src.inputs
    decisions, tr = run(inp, c)
    gate = tr.gate
    if src.rtl_gate is not None:
        # The RTL's last tick has no row after it; leave it ungated.
        gate = np.zeros(tr.gate.size, bool)
        n = min(gate.size, src.rtl_gate.size)
        gate[:n] = src.rtl_gate[:n]
    alarm = (tr.count >= c.count_threshold) & ~gate
    hb = inp.hb_rel_us
    onsets = np.flatnonzero(alarm & ~np.r_[False, alarm[:-1]])
    contact = None
    if src.kind == "open loop":
        lead0, _ = src.lead_speed(src.start_ns)
        contact = None if lead0 is None else round(lead0 * US_PER_S)
    match = _rtl_match(src, tr.count)
    picks = onsets
    if early:
        if contact is None and onsets.size:
            # A capture has no contact (the drone stopped): use the first alarm's time plus its lead, at cruise speed.
            lead_a, _ = src.lead_speed(src.start_ns + int(hb[onsets[0]]) * NS_PER_US)
            contact = None if lead_a is None else int(hb[onsets[0]]) + round(lead_a * US_PER_S)
        if contact is None:
            raise ValueError(f"{path.name}: --early needs a contact or an alarm with a lead")
        before = np.flatnonzero(~gate & (hb < contact - EARLY_WINDOW_US))
        picks = before[[int(np.argmax(tr.count[before]))]] if before.size else before
    if picks.size == 0:
        return AlarmTrace(path.name, src.kind, None, None, None, None, None, tr.count, gate, hb, None, None, None,
                          None, hb[onsets], contact, match)
    k = int(picks[0])
    t_ns = src.start_ns + int(hb[k]) * NS_PER_US
    lead, speed = src.lead_speed(t_ns)

    keep_idx = np.flatnonzero(tr.keep)
    x, y = inp.x[keep_idx], inp.y[keep_idx]
    sel = counted_events(inp, tr, c, k)
    if int(sel.sum()) != int(tr.count[k]):
        raise AssertionError(f"{path.name}: {sel.sum()} counted events, model count {tr.count[k]}")
    gx, gy = gradients_us(inp, tr.keep, c)
    cx, cy = centred(x) / 2, centred(y) / 2
    tau = tr.tau * TTC_UNIT_US / US_PER_S

    pos, rot = src.pose(t_ns)
    poles = [o for o in src.scenario.obstacles if o.shape == "pole"]
    mask = None
    cam_ttc = None
    if poles:
        mask = np.zeros((CAMERA_SIZE_PX, CAMERA_SIZE_PX), bool)
        for o in poles:
            mask |= pole_mask(o, pos, rot)
        # What an ideal looming estimate would see: camera to the pole's near surface, over speed.
        cam = pos + rot[:, 0] * CAMERA_X_OFFSET_M
        cam_ttc = min(float(np.hypot(o.x_m - cam[0], o.y_m - cam[1])) - o.diameter_m / 2 for o in poles) / speed
    hz, top = wall_rows(pos, rot)
    events = AlarmEvents(
        t_rel_us=inp.t_rel_us[keep_idx][sel], x=x[sel], y=y[sel], tau_s=tau[sel],
        tau_x_s=(gx * cx / US_PER_S)[sel], tau_y_s=(gy * cy / US_PER_S)[sel],
        gx_us=gx[sel], gy_us=gy[sel], region=classify(x[sel], y[sel], mask, hz, top),
    )
    kind = f"{src.kind}, highest count over 3 s before contact" if early else src.kind
    return AlarmTrace(path.name, kind, k, int(hb[k]), lead, cam_ttc, speed, tr.count, gate, hb, events, mask,
                      hz, src.frame(t_ns), hb[onsets], contact, match)


def _num(v: float | None, fmt: str) -> str:
    return "-" if v is None else format(v, fmt)


def summary_line(a: AlarmTrace) -> str:
    if a.events is None:
        return f"{a.name:28s} {a.kind}: no alarm"
    e = a.events
    n = e.region.size
    pix, top = e.pixels()
    share = " ".join(f"{r} {np.count_nonzero(e.region == r)}" for r in REGIONS)
    y_dom = np.count_nonzero(np.abs(e.tau_y_s) > np.abs(e.tau_x_s))
    what = f"count {int(a.count[a.tick])} at" if "highest" in a.kind else "alarm"
    return (f"{a.name:28s} {a.kind}: {what} {a.alarm_rel_us / US_PER_S:.3f} s, lead {_num(a.lead_s, '.2f')} s, "
            f"true camera TTC {_num(a.camera_ttc_s, '.2f')} s, counted {n} events from {pix} pixels "
            f"(most from one pixel {top}); {share}; event tau median {np.median(e.tau_s):.2f} s; "
            f"vertical term larger in {y_dom}/{n}")


def detail(a: AlarmTrace) -> str:
    lines = [summary_line(a)]
    if a.rtl_match is not None:
        lines.append(f"  {a.rtl_match}")
    if a.events is None:
        return "\n".join(lines) + "\n"
    e = a.events
    lines += [f"  alarm tick {a.tick}, alarm onsets in the run (s): "
              f"{np.round(a.alarm_onsets_rel_us / US_PER_S, 3).tolist()}",
              f"  speed {a.speed_mps:.2f} m/s; wall foot straight ahead at row {a.horizon_row:.1f}",
              "  t_rel s     x   y  region   tau s  tau_x s  tau_y s   gx us   gy us"]
    for k in np.argsort(e.t_rel_us, kind="stable"):
        lines.append(f"  {e.t_rel_us[k] / US_PER_S:9.6f} {e.x[k]:3d} {e.y[k]:3d}  {e.region[k]:7s} {e.tau_s[k]:6.3f}"
                     f"  {e.tau_x_s[k]:7.3f}  {e.tau_y_s[k]:7.3f} {e.gx_us[k]:7d} {e.gy_us[k]:7d}")
    return "\n".join(lines) + "\n"


def plot(a: AlarmTrace, png: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    c = rtl_config()
    fig, axes = plt.subplots(1, 3, figsize=(16, 5.2), gridspec_kw={"width_ratios": [1, 1.6, 1]})
    ax = axes[0]
    if a.frame is not None:
        ax.imshow(a.frame, cmap="gray", vmin=0, vmax=255)
    if a.pole_mask is not None:
        ax.contour(a.pole_mask, levels=[0.5], colors="tab:cyan", linewidths=0.8)
    ax.add_patch(plt.Rectangle((c.roi_col_min - 0.5, -0.5), c.roi_col_max - c.roi_col_min + 1, c.roi_row_max,
                               fill=False, ec="tab:orange", lw=1))
    if a.horizon_row is not None:
        ax.axhline(a.horizon_row, color="tab:green", lw=0.6, ls="--")
    if a.events is not None:
        sc = ax.scatter(a.events.x, a.events.y, c=a.events.tau_s, cmap="autumn", s=14, vmin=0.1, vmax=1.5,
                        edgecolors="k", linewidths=0.3)
        fig.colorbar(sc, ax=ax, fraction=0.046, label="event time to contact (s)")
    ax.set_xlim(-0.5, CAMERA_SIZE_PX - 0.5)
    ax.set_ylim(CAMERA_SIZE_PX - 0.5, -0.5)
    ax.set_title("camera frame at the alarm with the counted events\n"
                 "(orange ROI, cyan pole from truth, green wall foot)", fontsize=9)

    ax = axes[1]
    t = a.hb_rel_us / US_PER_S
    top_y = max(int(a.count.max()), c.count_threshold) * 1.05
    ax.fill_between(t, 0, top_y, where=a.gate.astype(bool), color="0.85", step="mid", label="rotation gate")
    ax.plot(t, a.count, lw=0.7, color="tab:blue", label="count (looming ROI events in window)")
    ax.axhline(c.count_threshold, color="k", lw=0.6, ls=":", label=f"threshold {c.count_threshold}")
    if a.contact_rel_us is not None:
        contact = a.contact_rel_us / US_PER_S
        ax.axvline(contact, color="tab:red", lw=0.8, label="contact (open loop)")
        ax.axvspan(contact - 3.0, contact, color="tab:green", alpha=0.1, label="last 3 s (decision 30)")
    for on in a.alarm_onsets_rel_us / US_PER_S:
        ax.axvline(on, color="tab:purple", lw=0.5, ls="--")
    ax.set_xlabel("time since run start (s)")
    ax.set_ylim(0, top_y)
    ax.legend(fontsize=7, loc="upper left")
    ax.set_title(f"{a.name} ({a.kind}): detector count; dashed purple = alarm onsets", fontsize=9)

    ax = axes[2]
    if a.events is not None:
        e = a.events
        for r, col in zip(REGIONS, ("tab:cyan", "tab:green", "tab:brown", "tab:olive", "tab:gray")):
            m = e.region == r
            if m.any():
                ax.scatter(e.tau_x_s[m], e.tau_y_s[m], s=12, color=col, label=f"{r} ({m.sum()})")
        ax.axhline(0, color="0.8", lw=0.5)
        ax.axvline(0, color="0.8", lw=0.5)
        ax.set_xlabel("tau from horizontal neighbours, gx*cx (s)")
        ax.set_ylabel("tau from vertical neighbours, gy*cy (s)")
        pix, most = e.pixels()
        ax.set_title(f"each counted event's tau, split by axis\n{e.region.size} events from {pix} pixels "
                     f"(max {most} from one); true camera TTC {_num(a.camera_ttc_s, '.2f')} s; "
                     f"lead {_num(a.lead_s, '.2f')} s", fontsize=9)
        ax.legend(fontsize=7)
    fig.tight_layout()
    png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png, dpi=110)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("runs", type=Path, nargs="+", help="open-loop recordings or closed-loop capture runs")
    parser.add_argument("--png", type=Path, help="write <name>_<kind>_alarm.png for each run into this folder")
    parser.add_argument("--summary", action="store_true", help="one line per run, no event list")
    parser.add_argument("--early", action="store_true",
                        help="trace the highest count more than 3 s before contact instead of the first alarm")
    args = parser.parse_args(argv)
    for path in args.runs:
        a = trace(path, with_frames=args.png is not None, early=args.early)
        print(summary_line(a) if args.summary else detail(a))
        if args.png is not None and a.events is not None:
            tag = ("capture" if a.kind.startswith("closed") else "recording") + ("_early" if args.early else "")
            plot(a, args.png / f"{a.name}_{tag}_alarm.png")
        sys.stdout.flush()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Stimulus files for mantis_top_tb.sv and the comparison of its output with
the fixed-point model. Paced modes:

- compressed: each input in its own cycle (except some heartbeats, which share
  the cycle of the input before them), a random gap of 0 to `gap_max`
  idle cycles, plus `cycles_per_us` idle cycles per microsecond of sensor time,
  so the maps' background sweeper keeps up as it would in real time.
- realtime: each input in the cycle of its timestamp at 100 MHz (t_us x 100),
  the way the lockstep bridge releases them; inputs that share a cycle slot
  move to the next free cycle, and a heartbeat follows its batch.
- burst: as realtime, but each batch's events leave back to back right after
  the previous heartbeat, to overload the FIFO while heartbeats keep their
  real spacing.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from model.dataset import Inputs
from model.fixed_model import FixedConfig
from model.fixed_model import run as run_fixed

KIND_EVENT, KIND_GYRO, KIND_HB = 0, 1, 2
MERGE = -1
RECORD_BYTES = 24
CYCLES_PER_US = 100
CNT_W = 21


def _event_words(inp: Inputs) -> np.ndarray:
    t = inp.t_us.astype(np.uint64)
    return (t << np.uint64(16)) | (inp.y.astype(np.uint64) << np.uint64(9)) | (
        inp.x.astype(np.uint64) << np.uint64(2)) | (inp.pol.astype(np.uint64) << np.uint64(1))


def schedule(inp: Inputs, mode: str, rng: np.random.Generator, gap_max: int = 24,
             cycles_per_us: int = 4) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Order of all inputs (kind, index into its array) and the idle gap before each."""
    g_rel = (inp.gyro_t_us.astype(np.int64) - inp.t0_us) % 2**32
    t = np.r_[inp.t_rel_us, g_rel, inp.hb_rel_us]
    kind = np.r_[np.full(inp.t_us.size, KIND_EVENT), np.full(g_rel.size, KIND_GYRO),
                 np.full(inp.hb_rel_us.size, KIND_HB)]
    index = np.r_[np.arange(inp.t_us.size), np.arange(g_rel.size), np.arange(inp.hb_rel_us.size)]
    # Same time: events, then gyro, then the heartbeat that closes the batch (decision 32).
    # Events keep their arrival order (lexsort is stable).
    order = np.lexsort((kind, t))
    t, kind, index = t[order], kind[order], index[order]
    n = t.size
    if mode == "compressed":
        dt = np.diff(t, prepend=t[0])
        gaps = rng.integers(0, gap_max + 1, n) + cycles_per_us * dt
        # A third of the heartbeats share a cycle with the event or gyro sample
        # before them (MERGE), which then belongs to the tick that heartbeat closes.
        prev_not_hb = np.r_[False, kind[:-1] != KIND_HB]
        merge = (kind == KIND_HB) & prev_not_hb & (rng.random(n) < 1 / 3)
        gaps[merge] = MERGE
    elif mode in ("realtime", "burst"):
        release = t.copy()
        if mode == "burst":
            hb = inp.hb_rel_us
            ev = kind == KIND_EVENT
            batch = np.searchsorted(hb, t[ev], side="left")
            release[ev] = np.where(batch > 0, hb[np.maximum(batch - 1, 0)], 0)
        target = release * CYCLES_PER_US + np.where(kind == KIND_HB, CYCLES_PER_US - 1, 0)
        cycle = np.arange(n) + np.maximum.accumulate(target - np.arange(n))
        gaps = np.diff(cycle, prepend=-1) - 1
    else:
        raise ValueError(mode)
    return kind, index, gaps.astype(np.int64)


def write_stimulus(path: Path, inp: Inputs, kind: np.ndarray, index: np.ndarray, gaps: np.ndarray) -> None:
    n = kind.size
    buf = np.zeros((n, RECORD_BYTES), np.uint8)
    buf[:, 0:4] = np.maximum(gaps, 0).astype(">u4").view(np.uint8).reshape(n, 4)
    buf[:, 4] = 1 << kind
    ev = kind == KIND_EVENT
    words = _event_words(inp)[index[ev]].astype(">u8").view(np.uint8).reshape(-1, 8)
    buf[ev, 5:11] = words[:, 2:8]
    gy = kind == KIND_GYRO
    gi = index[gy]
    buf[gy, 11:15] = inp.gyro_t_us[gi].astype(">u4").view(np.uint8).reshape(-1, 4)
    for axis in range(3):
        col = inp.gyro_q4_12[gi, axis].astype(">i2").view(np.uint8).reshape(-1, 2)
        buf[gy, 15 + 2 * axis:17 + 2 * axis] = col
    # A merged heartbeat sets its flag on the record before it; heartbeats carry no payload.
    merged = np.flatnonzero(gaps == MERGE)
    buf[merged - 1, 4] |= 1 << KIND_HB
    buf = np.delete(buf, merged, axis=0)
    path.write_bytes(buf.tobytes())


@dataclass
class Output:
    kept: list[int] = field(default_factory=list)
    tau: list[int] = field(default_factory=list)
    looming: list[int] = field(default_factory=list)
    decisions: list[int] = field(default_factory=list)
    latency: list[int] = field(default_factory=list)
    # (action, t_us, cycles since the newest heartbeat, decisions before it)
    commands: list[tuple[int, int, int, int]] = field(default_factory=list)
    counters: int = 0
    cycles: int = 0
    fault: int = 0


def read_output(path: Path) -> Output:
    out = Output()
    for line in path.read_text().splitlines():
        tag, *rest = line.split()
        if tag == "F":
            out.kept.append(int(rest[0], 16))
        elif tag == "T":
            v = int(rest[0], 16)
            out.tau.append(v - (1 << 26) if v >> 25 else v)
            out.looming.append(int(rest[1]))
        elif tag == "D":
            out.decisions.append(int(rest[0], 16))
            out.latency.append(int(rest[1]))
        elif tag == "M":
            cmd = int(rest[0], 16)
            out.commands.append((cmd >> 32, cmd & 0xFFFF_FFFF, int(rest[1]), int(rest[2])))
        elif tag == "C":
            out.counters, out.cycles, out.fault = int(rest[0], 16), int(rest[1]), int(rest[2], 16)
    return out


ACT_CRUISE, ACT_BRAKE = 0, 1


def expected_commands(decisions: list[int]) -> list[tuple[int, int, int]]:
    """control_fsm's command changes for a replay whose sources never stop:
    CRUISE once a heartbeat and a gyro sample have arrived (before the first
    decision), then BRAKE at the first alarm, latched (decision 38).
    Each is (action, t_us, decisions before the change)."""
    out = [(ACT_CRUISE, 0, 0)]
    for i, word in enumerate(decisions):
        if (word >> 98) & 1:
            out.append((ACT_BRAKE, word & 0xFFFF_FFFF, i + 1))
            break
    return out


def pack_decision(alarm, side, gate, count, left, right, newest) -> int:
    return ((int(alarm) << 98) | (int(side) << 96) | (int(gate) << 95) | (int(count) << 74)
            | (int(left) << 53) | (int(right) << 32) | int(newest))


def unpack_counters(word: int) -> dict[str, int]:
    return {"accepted": (word >> 112) & 0xFFFF_FFFF, "filtered": (word >> 80) & 0xFFFF_FFFF,
            "dropped": (word >> 48) & 0xFFFF_FFFF, "alarms": (word >> 32) & 0xFFFF,
            "ticks": word & 0xFFFF_FFFF}


@dataclass
class Expected:
    kept: np.ndarray
    tau: np.ndarray
    looming: np.ndarray
    decisions: list[int]
    filtered: int
    alarm_rises: int
    alarm_ticks: int
    ticks: int


def expected(inp: Inputs, c: FixedConfig) -> Expected:
    dec, tr = run_fixed(inp, c)
    kept_words = _event_words(inp)[tr.keep]
    kept_t = inp.t_us[tr.keep]
    n = inp.hb_rel_us.size
    last = np.searchsorted(tr.tick, np.arange(n), side="right") - 1
    newest = np.where(last >= 0, kept_t[np.maximum(last, 0)], 0)
    words = [pack_decision(*row) for row in zip(dec.alarm, dec.side, tr.gate, tr.count, tr.left,
                                                    tr.right, newest)]
    alarm = dec.alarm.astype(bool)
    rises = int(np.sum(alarm & ~np.r_[False, alarm[:-1]]))
    return Expected(kept=kept_words, tau=tr.tau, looming=tr.looming.astype(int), decisions=words,
                    filtered=int((~tr.keep).sum()), alarm_rises=rises, alarm_ticks=int(alarm.sum()), ticks=n)


def mismatches(got, want) -> tuple[int, int]:
    """(compared, mismatched); a length difference counts every missing or extra word."""
    got, want = np.asarray(got, dtype=object), np.asarray(want, dtype=object)
    m = min(got.size, want.size)
    bad = int(np.sum(got[:m] != want[:m])) + abs(got.size - want.size)
    return max(got.size, want.size), bad

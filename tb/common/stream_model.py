"""Builds the item stream a stage of mantis_top sees, and the fixed model's
answer for it, from one set of detector inputs. Shared by the stage tests."""

from __future__ import annotations

from dataclasses import dataclass, replace

import numpy as np

from model.dataset import Inputs
from model.fixed_model import FixedConfig, FixedTrace
from model.fixed_model import run as run_fixed
from tbutil import pack_event

IS_TICK, GYRO_FAST, T_VALID = 1 << 50, 1 << 49, 1 << 48


def cfg_word(c: FixedConfig, ego_comp_en: int = 0) -> int:
    """cfg_t packed in declaration order, first field most significant."""
    fields = [
        (ego_comp_en, 1), (c.filter_age_max, 16), (c.gate_q4_12, 16), (c.gate_hold_ticks, 8),
        (c.roi_col_min, 7), (c.roi_col_max, 7), (c.roi_row_max, 8), (c.age_max, 16),
        (c.tau_min, 22), (c.tau_max, 22), (c.window_ticks, 6), (c.count_threshold, 21),
        (c.lever_min, 7),
    ]
    word = 0
    for value, bits in fields:
        word = (word << bits) | (int(value) & ((1 << bits) - 1))
    return word


def per_tick_gyro(inp: Inputs, c: FixedConfig) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """For each tick: any sample above the gate rate, the newest gyro time (unwrapped), whether any was seen."""
    hb = inp.hb_rel_us
    g_rel = (inp.gyro_t_us.astype(np.int64) - inp.t0_us) % 2**32
    fast = np.abs(inp.gyro_q4_12.astype(np.int64)).max(axis=1) > c.gate_q4_12
    tick = np.searchsorted(hb, g_rel, side="left")
    n = hb.size
    any_fast = np.zeros(n, bool)
    any_fast[tick[(tick < n) & fast]] = True
    last = np.searchsorted(g_rel, hb, side="right") - 1
    seen = last >= 0
    newest = np.where(seen, g_rel[np.maximum(last, 0)], 0)
    return any_fast, newest, seen


@dataclass
class Stage:
    """Items after the noise filter (kept events and markers) and the model's trace."""

    words: list[int]
    trace: FixedTrace
    kept_t_rel: np.ndarray


def filtered_stream(inp: Inputs, c: FixedConfig) -> Stage:
    _, trace = run_fixed(inp, c)
    keep = trace.keep
    t_rel = inp.t_rel_us[keep]
    x, y = inp.x[keep], inp.y[keep]
    fast, g_newest, g_seen = per_tick_gyro(inp, c)
    hb = inp.hb_rel_us
    words: list[int] = []
    k = 0
    for i in range(t_rel.size):
        while k < hb.size and t_rel[i] > hb[k]:
            words.append(marker_word(fast[k], g_seen[k], g_newest[k], inp.t0_us))
            k += 1
        words.append(T_VALID | pack_event((int(t_rel[i]) + inp.t0_us) % 2**32, int(x[i]), int(y[i])))
    while k < hb.size:
        words.append(marker_word(fast[k], g_seen[k], g_newest[k], inp.t0_us))
        k += 1
    return Stage(words=words, trace=trace, kept_t_rel=t_rel)


def marker_word(fast: bool, seen: bool, t_rel: int, t0_us: int) -> int:
    t = (int(t_rel) + t0_us) % 2**32 if seen else 0
    return IS_TICK | (GYRO_FAST if fast else 0) | (T_VALID if seen else 0) | (t << 16)


def with_random_gyro(inp: Inputs, rng: np.random.Generator, p_fast: float, gate_q4_12: int) -> Inputs:
    gyro = inp.gyro_q4_12.copy()
    hit = rng.random(gyro.shape[0]) < p_fast
    axis = rng.integers(0, 3, gyro.shape[0])
    sign = rng.choice([-1, 1], gyro.shape[0])
    gyro[hit, axis[hit]] = sign[hit] * (gate_q4_12 + rng.integers(0, 2, hit.sum()))
    return replace(inp, gyro_q4_12=gyro)

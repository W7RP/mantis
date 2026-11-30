"""Synthetic sensor streams for the model tests."""

import numpy as np

from model.dataset import Inputs
from model.float_model import FrontEnd

TICK_US = 2000
QUIET = FrontEnd(filter_window_us=5000, gate_radps=0.1, gate_hold_ticks=0)


def make_inputs(t_rel_us, x, y, t0_us=0, duration_us=None, gyro_radps=0.0):
    t_rel_us = np.asarray(t_rel_us, np.int64)
    end = int(duration_us if duration_us is not None else t_rel_us.max() + TICK_US)
    hb = np.arange(TICK_US, end + 1, TICK_US, dtype=np.int64)
    g_t = np.arange(1000, end + 1, 1000, dtype=np.int64)
    gyro = np.zeros((g_t.size, 3), np.int16)
    gyro[:, 1] = int(gyro_radps * 4096)
    wrap = lambda t: ((t + t0_us) % 2**32).astype(np.uint32)  # noqa: E731
    return Inputs(
        name="synthetic",
        t_us=wrap(t_rel_us),
        x=np.asarray(x, np.int64),
        y=np.asarray(y, np.int64),
        pol=np.ones(t_rel_us.size, np.int64),
        hb_t_us=wrap(hb),
        gyro_t_us=wrap(g_t),
        gyro_q4_12=gyro,
        t0_us=t0_us,
    )


def looming_square(tau_s=1.0, start_half_px=6.0, step_us=200):
    """Edges of a square centred in the image, growing as exp(t / tau) (pure approach)."""
    t, x, y = [], [], []
    last = {}
    # Long enough for the square to grow from start_half_px to 40 px.
    for k in range(int(2.5 * tau_s * 1e6 // step_us)):
        now = k * step_us
        h = start_half_px * np.exp(now / 1e6 / tau_s)
        if h > 40:
            break
        lo, hi = int(round(63.5 - h)), int(round(63.5 + h))
        if last.get("lo") == lo:
            continue
        last["lo"] = lo
        for v in range(lo, hi + 1):
            for px, py in ((lo, v), (hi, v), (v, lo), (v, hi)):
                t.append(now)
                x.append(px)
                y.append(py)
    order = np.argsort(np.asarray(t), kind="stable")
    return np.asarray(t)[order], np.asarray(x)[order], np.asarray(y)[order]

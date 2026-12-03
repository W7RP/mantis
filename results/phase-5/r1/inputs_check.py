"""Gyro bias, rotation gate and background noise around the early S1 alarms (reads the open-loop recordings)."""
import sys
from pathlib import Path
import numpy as np
from sim.recording import gyro_model, load_run
from model.dataset import load_dev
from model.fixed_model import run
from sim.closed_loop import rtl_config

for name in sys.argv[1:]:
    p = Path(name)
    rec, s, st = load_run(p)
    _, bias = gyro_model(np.zeros((1, 3)), rec.meta["seed"])
    inp, truth = load_dev(p)
    _, tr = run(inp, rtl_config())
    hb = inp.hb_rel_us / 1e6
    g = np.flatnonzero(tr.gate)
    rate = np.abs(inp.gyro_q4_12.astype(float)).max(axis=1) / 4096
    gt = ((inp.gyro_t_us.astype(np.int64) - inp.t0_us) % 2**32) / 1e6
    print(f"{p.name}: gyro bias (rad/s) {np.round(bias, 4).tolist()}, noise rate {s.noise_rate_hz_per_px} Hz/px")
    print(f"  gated ticks {g.size}, last gated tick {hb[g[-1]]:.3f} s" if g.size else "  never gated")
    print(f"  max |gyro| any axis after 2 s: {rate[gt > 2].max():.3f} rad/s (gate {rtl_config().gate_q4_12 / 4096:.3f})")

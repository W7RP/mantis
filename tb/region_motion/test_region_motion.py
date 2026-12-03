from dataclasses import replace

import numpy as np
from cocotb.triggers import FallingEdge, ReadOnly
from stream_model import filtered_stream, with_random_gyro
from tbutil import Sink, Source, make_rng, run, signed, start

import cocotb
from model.fixed_model import FixedConfig
from model.float_model import Roi, TtcParams
from model.params import FRONT_END, TTC
from model.tests.synthetic import looming_square, make_inputs

# One-tick windows make the model's window sums the per-tick counts this stage emits.
CFG = replace(FixedConfig.from_float(FRONT_END, TTC), window_ticks=1)
CLEAR_CYCLES = 128 * 128
TAU_W = 26


def idle(c: FixedConfig) -> dict:
    return {"in_valid": 0, "in_data": 0, "out_ready": 0, "roi_col_min": c.roi_col_min,
            "roi_col_max": c.roi_col_max, "roi_row_max": c.roi_row_max, "age_max": c.age_max,
            "tau_min": c.tau_min & ((1 << 22) - 1), "tau_max": c.tau_max & ((1 << 22) - 1),
            "lever_min": c.lever_min}


def scene(rng: np.random.Generator, t0_us: int, tau_s: float):
    """A looming square plus uniform clutter, with edge pixels, in time order."""
    t, x, y = looming_square(tau_s=tau_s, start_half_px=4.0)
    n = t.size // 3
    ct = rng.integers(0, int(t.max()), n)
    cx = rng.choice(np.r_[np.arange(128), [0, 0, 127, 127]], n)
    cy = rng.choice(np.r_[np.arange(128), [0, 0, 127, 127]], n)
    order = np.argsort(np.r_[t, ct], kind="stable")
    inp = make_inputs(np.r_[t, ct][order], np.r_[x, cx][order], np.r_[y, cy][order], t0_us=t0_us)
    return with_random_gyro(inp, rng, 0.05, CFG.gate_q4_12)


def expected_counts(stage, inp):
    tr = stage.trace
    n = inp.hb_rel_us.size
    kept_tick = tr.tick
    out = []
    from stream_model import per_tick_gyro

    fast, _, _ = per_tick_gyro(inp, CFG)
    for k in range(n):
        upto = np.flatnonzero(kept_tick <= k)
        newest = 0 if upto.size == 0 else (int(stage.kept_t_rel[upto[-1]]) + inp.t0_us) % 2**32
        word = (int(fast[k]) << 80) | (int(tr.count[k]) << 64) | (int(tr.left[k]) << 48)
        word |= (int(tr.right[k]) << 32) | newest
        out.append(word)
    return out


class TauTap:
    def __init__(self, dut):
        self.dut, self.got = dut, []

    def drive(self):
        pass

    def observe(self):
        if int(self.dut.event_now.value):
            self.got.append(signed(int(self.dut.tau.value), TAU_W))


async def check(dut, inp, rng, p_valid=0.6, p_ready=0.5):
    stage = filtered_stream(inp, CFG)
    want = expected_counts(stage, inp)
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, p_valid, rng)
    src.extend(stage.words)
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, p_ready, rng)
    tap = TauTap(dut)
    span_ms = int(inp.hb_rel_us[-1]) // 1000
    limit = CLEAR_CYCLES * (span_ms // 33 + 3) + 30 * len(stage.words)
    await run(dut, [src, sink, tap], limit, until=lambda: len(sink.got) == len(want))
    assert tap.got == [int(v) for v in stage.trace.tau[: len(tap.got)]], "tau differs"
    assert len(tap.got) == stage.trace.tau.size
    for k, (g, w) in enumerate(zip(sink.got, want)):
        assert g == w, f"tick {k}: got {g:x}, expected {w:x}"
    assert len(sink.got) == len(want)
    looming = int(stage.trace.looming.sum())
    dut._log.info("kept events %d, looming %d, ticks %d", stage.trace.tau.size, looming, len(want))
    assert looming > 0


@cocotb.test()
async def test_tau_and_tick_counts_match_the_model(dut):
    rng = make_rng(dut)
    await start(dut, idle(CFG))
    await check(dut, scene(np.random.default_rng(rng.getrandbits(32)), 0, 0.8), rng)


@cocotb.test()
async def test_tau_and_tick_counts_match_the_model_across_the_32_bit_wrap(dut):
    rng = make_rng(dut)
    await start(dut, idle(CFG))
    await check(dut, scene(np.random.default_rng(rng.getrandbits(32)), 2**32 - 600_000, 1.2), rng)


@cocotb.test()
async def test_empty_ticks_report_zero_counts(dut):
    rng = make_rng(dut)
    await start(dut, idle(CFG))
    inp = make_inputs([500, 501, 900], [10, 11, 12], [10, 10, 10], duration_us=40_000)
    stage = filtered_stream(inp, CFG)
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, 1.0, rng)
    src.extend(stage.words)
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 0.5, rng)
    await run(dut, [src, sink], 3 * CLEAR_CYCLES + 2000, until=lambda: len(sink.got) == 20)
    assert len(sink.got) == 20
    newest = 900
    assert all(w & ((1 << 80) - 1) == newest for w in sink.got), "counts must be zero, newest held"


@cocotb.test()
async def test_reset_mid_stream_clears_counts(dut):
    rng = make_rng(dut)
    await start(dut, idle(CFG))
    inp = scene(np.random.default_rng(rng.getrandbits(32)), 0, 0.8)
    stage = filtered_stream(inp, CFG)
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, 0.8, rng)
    src.extend(stage.words)
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 0.8, rng)
    await run(dut, [src, sink], CLEAR_CYCLES + 3000)
    await FallingEdge(dut.clk)
    dut.rst.value = 1
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    dut.in_valid.value = 0
    await ReadOnly()
    assert int(dut.out_valid.value) == 0
    await FallingEdge(dut.clk)
    await check(dut, scene(np.random.default_rng(rng.getrandbits(32)), 50_000, 1.0), rng)

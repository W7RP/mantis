import numpy as np
from cocotb.triggers import FallingEdge
from tbutil import Sink, Source, make_rng, run, start

import cocotb
from model.float_model import _hold, _side, window_sum

W_MAX = 32
CNT_W = 21


def pack_counts(fast, roi, left, right, newest):
    return (int(fast) << 80) | (int(roi) << 64) | (int(left) << 48) | (int(right) << 32) | int(newest)


def unpack_decision(word):
    m = (1 << CNT_W) - 1
    return {
        "alarm": (word >> 98) & 1,
        "side": (word >> 96) & 3,
        "gate": (word >> 95) & 1,
        "count": (word >> 74) & m,
        "left": (word >> 53) & m,
        "right": (word >> 32) & m,
        "newest": word & 0xFFFF_FFFF,
    }


def model_decisions(fast, roi, left, right, newest, window, hold, threshold):
    w = min(max(window, 1), W_MAX)
    count = window_sum(roi, w)
    left_n, right_n = window_sum(left, w), window_sum(right, w)
    gate = _hold(fast, hold)
    alarm = (count >= threshold) & ~gate
    side = _side(left_n, right_n)
    rows = [
        {"alarm": int(alarm[k]), "side": int(side[k]), "gate": int(gate[k]), "count": int(count[k]),
         "left": int(left_n[k]), "right": int(right_n[k]), "newest": int(newest[k])}
        for k in range(roi.size)
    ]
    rises = int(np.sum(alarm & ~np.r_[False, alarm[:-1]]))
    return rows, rises


def random_ticks(rng: np.random.Generator, n: int):
    big = rng.random(n) < 0.03
    roi = np.where(big, rng.integers(0, 65536, n), rng.integers(0, 12, n))
    left = np.where(rng.random(n) < 0.03, 65535, rng.integers(0, 15, n))
    right = rng.integers(0, 15, n)
    fast = rng.random(n) < 0.04
    newest = rng.integers(0, 2**32, n)
    return fast, roi, left, right, newest


async def check(dut, rng, window, hold, threshold, n=600):
    await FallingEdge(dut.clk)
    dut.rst.value = 1
    dut.window_ticks.value = window
    dut.gate_hold_ticks.value = hold
    dut.count_threshold.value = threshold
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    ticks = random_ticks(np.random.default_rng(rng.getrandbits(32)), n)
    want, rises = model_decisions(*ticks, window, hold, threshold)
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, 0.5, rng)
    src.extend(pack_counts(*row) for row in zip(*ticks))
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 0.5, rng)
    await run(dut, [src, sink], 10 * n, until=lambda: len(sink.got) == n)
    got = [unpack_decision(w) for w in sink.got]
    for k, (g, w) in enumerate(zip(got, want)):
        assert g == w, f"window {window} hold {hold}: tick {k}: got {g}, expected {w}"
    assert len(got) == n
    assert int(dut.alarms.value) == rises
    dut._log.info("window %d hold %d threshold %d: %d alarm ticks, %d rises", window, hold, threshold,
                  sum(r["alarm"] for r in want), rises)


IDLE = {"in_valid": 0, "in_data": 0, "out_ready": 0, "window_ticks": 10, "gate_hold_ticks": 25,
        "count_threshold": 40}


@cocotb.test()
async def test_decisions_match_the_model_for_the_chosen_config(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    await check(dut, rng, window=10, hold=25, threshold=40)


@cocotb.test()
async def test_decisions_match_the_model_at_window_and_hold_limits(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    for window, hold, threshold in ((1, 0, 1), (32, 0, 100), (25, 3, 500), (2, 255, 20)):
        await check(dut, rng, window, hold, threshold)


@cocotb.test()
async def test_window_out_of_range_is_clamped(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    await check(dut, rng, window=0, hold=2, threshold=10)
    await check(dut, rng, window=63, hold=2, threshold=10)

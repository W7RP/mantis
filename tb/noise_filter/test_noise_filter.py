from cocotb.triggers import FallingEdge, ReadOnly
from tbutil import Sink, Source, make_rng, pack_event, run, start, unpack_event

import cocotb
from model.fixed_model import FixedConfig
from model.fixed_model import run as run_fixed
from model.float_model import Roi, TtcParams
from model.params import FRONT_END
from model.tests.synthetic import make_inputs

CFG = FixedConfig.from_float(FRONT_END, TtcParams(Roi(8, 68), 250_000, 0.1, 1.5, 10, 40))
IS_TICK, T_VALID = 1 << 50, 1 << 48
CLEAR_CYCLES = 128 * 128
EDGE = (0, 1, 126, 127)
IDLE = {"in_valid": 0, "in_data": 0, "out_ready": 0, "filter_age_max": CFG.filter_age_max}


def stimulus(rng, n, t0_us):
    """Events in arrival order (relative us, x, y) and the item words with markers among them."""
    t, times, xs, ys, words, kinds = 0, [], [], [], [], []
    for _ in range(n):
        if rng.random() < 0.08:
            words.append(IS_TICK | T_VALID | (((t0_us + t) % 2**32) << 16))
            kinds.append("tick")
            continue
        t += rng.choice([0, 1, 10, 100, 300, 1000, 4980, 5000, 5020, 5100])
        x = rng.choice(EDGE) if rng.random() < 0.3 else rng.randint(30, 36)
        y = rng.choice(EDGE) if rng.random() < 0.3 else rng.randint(30, 36)
        times.append(t)
        xs.append(x)
        ys.append(y)
        words.append(T_VALID | pack_event((t0_us + t) % 2**32, x, y))
        kinds.append("ev")
    return times, xs, ys, words, kinds


def unpack_item(word):
    return ("tick" if word & IS_TICK else "ev",) + unpack_event(word)


def expected(words, kinds, keep):
    out, it = [], iter(keep)
    for w, k in zip(words, kinds):
        if k == "tick" or next(it):
            out.append(w)
    return out


async def check_stream(dut, rng, t0_us, n=2500, p_valid=0.6, p_ready=0.6):
    times, xs, ys, words, kinds = stimulus(rng, n, t0_us)
    _, trace = run_fixed(make_inputs(times, xs, ys, t0_us=t0_us), CFG)
    want = expected(words, kinds, trace.keep)
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, p_valid, rng)
    src.extend(words)
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, p_ready, rng)
    # The source compresses time, so the sweeper mostly runs as forced passes,
    # one full sweep per 2^10 map units (33 ms) of stream time (decision 31).
    forced = times[-1] // (1024 * 32) + 2
    await run(dut, [src, sink], CLEAR_CYCLES * (forced + 1) + 40 * n, until=lambda: src.idle)
    # The last items can sit behind a forced pass, so allow one more full sweep.
    await run(dut, [src, sink], 2 * CLEAR_CYCLES, until=lambda: len(sink.got) >= len(want))
    await run(dut, [src, sink], 100)
    for i, (g, w) in enumerate(zip(sink.got, want)):
        assert g == w, f"output {i}: got {unpack_item(g)}, expected {unpack_item(w)}"
    assert len(sink.got) == len(want)
    assert int(dut.filtered.value) == int((~trace.keep).sum())
    dut._log.info("events %d kept %d", len(times), int(trace.keep.sum()))


@cocotb.test()
async def test_keeps_exactly_the_events_the_model_keeps(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    await check_stream(dut, rng, t0_us=0)


@cocotb.test()
async def test_keeps_exactly_the_model_events_across_the_32_bit_wrap(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    await check_stream(dut, rng, t0_us=2**32 - 1_000_000)


@cocotb.test()
async def test_reset_mid_stream_forgets_every_neighbour(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, 1.0, rng)
    src.extend(T_VALID | pack_event(100 + i, 40 + i % 2, 40) for i in range(50))
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 1.0, rng)
    await run(dut, [src, sink], CLEAR_CYCLES + 300)
    await FallingEdge(dut.clk)
    dut.rst.value = 1
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    dut.in_valid.value = 0
    await ReadOnly()
    assert int(dut.filtered.value) == 0
    # A neighbour written just before the reset must not keep this event.
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, 1.0, rng)
    src.extend([T_VALID | pack_event(200, 41, 41)])
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 1.0, rng)
    await run(dut, [src, sink], CLEAR_CYCLES + 100)
    assert sink.got == []
    assert int(dut.filtered.value) == 1

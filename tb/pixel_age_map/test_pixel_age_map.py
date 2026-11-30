import os

from cocotb.triggers import FallingEdge, ReadOnly
from tbutil import Sink, Source, make_rng, pack_event, run, start

import cocotb
from model.fixed import AGE_INVALID, STALE_UNITS
from model.fixed_model import AXIS_NEIGHBOURS
from model.neighbours import NEIGHBOURS_8, SENSOR_PX

K = int(os.environ["K"])
OFFSETS = NEIGHBOURS_8 if K == 8 else AXIS_NEIGHBOURS
IS_TICK, T_VALID = 1 << 50, 1 << 48
IDLE = {"in_valid": 0, "in_data": 0, "out_ready": 0}
CLEAR_CYCLES = SENSOR_PX * SENSOR_PX
EDGE = (0, 1, 2, 125, 126, 127)


class IdealMap:
    """The model's rule on unwrapped time: an entry is valid while younger than STALE_UNITS."""

    def __init__(self):
        self.last: dict[tuple[int, int], int] = {}

    def event(self, t_us: int, x: int, y: int) -> list[int]:
        ages = []
        for dx, dy in OFFSETS:
            q = (x + dx, y + dy)
            w = self.last.get(q)
            age = AGE_INVALID if w is None else (t_us >> 5) - (w >> 5)
            ages.append(age if age < STALE_UNITS else AGE_INVALID)
        self.last[(x, y)] = t_us
        return ages


def item_word(kind: str, t_us: int, x: int = 0, y: int = 0, t_valid: bool = True) -> int:
    if kind == "tick":
        return IS_TICK | (T_VALID if t_valid else 0) | ((t_us % 2**32) << 16)
    return T_VALID | pack_event(t_us % 2**32, x, y)


def expected_out(word: int, ages: list[int]) -> tuple[int, list[int]]:
    return word, ages


class Stimulus:
    def __init__(self, rng, t0: int):
        self.rng, self.t = rng, t0
        self.ideal = IdealMap()
        self.words: list[int] = []
        self.expected: list[tuple[int, list[int]]] = []

    def coord(self) -> int:
        r = self.rng.random()
        return self.rng.choice(EDGE) if r < 0.4 else self.rng.randint(60, 66)

    def add_event(self, step_us: int) -> None:
        self.t += step_us
        x, y = self.coord(), self.coord()
        word = item_word("ev", self.t, x, y)
        self.words.append(word)
        self.expected.append((word, self.ideal.event(self.t, x, y)))

    def add_marker(self) -> None:
        t_valid = self.rng.random() < 0.8
        word = item_word("tick", self.t - self.rng.randint(0, 2000), t_valid=t_valid)
        self.words.append(word)
        self.expected.append((word, [AGE_INVALID] * K))


def out_sink(dut, rng, p_ready):
    s = Sink(dut.out_valid, dut.out_data, dut.out_ready, p_ready, rng)
    observe = s.observe

    def with_ages():
        if observe():
            v = int(dut.out_ages.value)
            s.got[-1] = (s.got[-1], [(v >> (16 * i)) & 0xFFFF for i in range(K)])

    s.observe = with_ages
    return s


async def play(dut, rng, stim, p_valid=0.5, p_ready=0.5, cycles=None):
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, p_valid, rng)
    src.extend(stim.words)
    sink = out_sink(dut, rng, p_ready)
    # Generous: every forced pass (decision 31) costs a full sweep.
    limit = cycles or CLEAR_CYCLES + 40 * len(stim.words) + 100 * CLEAR_CYCLES
    await run(dut, [src, sink], limit, until=lambda: len(sink.got) == len(stim.words))
    return sink.got


def first_mismatch(got, expected):
    for i, (g, e) in enumerate(zip(got, expected)):
        if g != e:
            return f"item {i}: got {g}, expected {e}"
    return f"lengths {len(got)} vs {len(expected)}"


@cocotb.test()
async def test_ages_match_the_ideal_map_with_gaps_and_back_pressure(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    stim = Stimulus(rng, t0=10_000)
    for _ in range(3000):
        if rng.random() < 0.1:
            stim.add_marker()
        else:
            stim.add_event(rng.choice([0, 0, 1, 5, 31, 32, 200]))
    got = await play(dut, rng, stim)
    assert got == stim.expected, first_mismatch(got, stim.expected)


@cocotb.test()
async def test_long_silences_and_the_32_bit_wrap_read_exactly(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    stale_us = STALE_UNITS * 32
    stim = Stimulus(rng, t0=2**32 - 2_500_000)
    silences = [40_000, 1_100_000, stale_us - 64, stale_us + 64, 2 * stale_us, 2 * stale_us + 32, 3_500_000]
    for i in range(1200):
        if i % 100 == 50:
            stim.t += rng.choice(silences)
        if rng.random() < 0.15:
            stim.add_marker()
        else:
            stim.add_event(rng.choice([0, 1, 32, 300]))
    got = await play(dut, rng, stim, p_valid=0.7, p_ready=0.7)
    assert got == stim.expected, first_mismatch(got, stim.expected)


@cocotb.test()
async def test_marker_time_alone_keeps_the_sweeper_going(dut):
    """Events stop but tick markers carry gyro time on: a stamp older than one
    16-bit period must still read invalid when events resume."""
    rng = make_rng(dut)
    await start(dut, IDLE)
    stim = Stimulus(rng, t0=1000)
    stim.words.append(item_word("ev", stim.t, 63, 64))
    stim.expected.append((stim.words[-1], stim.ideal.event(stim.t, 63, 64)))
    # Ticks back to back leave the sweeper no idle cycle, so this also runs
    # about one forced pass per 17 markers.
    for _ in range(1100):
        stim.t += 2000
        stim.words.append(item_word("tick", stim.t))
        stim.expected.append((stim.words[-1], [AGE_INVALID] * K))
    stim.t += 2000
    stim.words.append(item_word("ev", stim.t, 64, 64))
    stim.expected.append((stim.words[-1], stim.ideal.event(stim.t, 64, 64)))
    got = await play(dut, rng, stim, p_valid=1.0, p_ready=1.0)
    assert got == stim.expected, first_mismatch(got, stim.expected)


@cocotb.test()
async def test_reset_mid_stream_clears_the_map(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    stim = Stimulus(rng, t0=5000)
    for _ in range(300):
        stim.add_event(rng.choice([0, 1, 32]))
    src = Source(dut.in_valid, dut.in_data, dut.in_ready, 0.8, rng)
    src.extend(stim.words)
    sink = out_sink(dut, rng, 0.8)
    await run(dut, [src, sink], CLEAR_CYCLES + 1500)
    assert sink.got, "nothing came out before the reset"
    await FallingEdge(dut.clk)
    dut.rst.value = 1
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    dut.in_valid.value = 0
    await ReadOnly()
    assert int(dut.out_valid.value) == 0
    # After the reset every pixel the first run wrote must read as never written.
    fresh = Stimulus(rng, t0=stim.t + 10)
    for (x, y) in list(stim.ideal.last)[:50]:
        fresh.t += 1
        word = item_word("ev", fresh.t, x, y)
        fresh.words.append(word)
        fresh.expected.append((word, fresh.ideal.event(fresh.t, x, y)))
    got = await play(dut, rng, fresh)
    assert got == fresh.expected, first_mismatch(got, fresh.expected)

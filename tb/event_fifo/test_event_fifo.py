import os

from cocotb.triggers import FallingEdge, ReadOnly
from tbutil import Sink, make_rng, pack_event, run, start

import cocotb

DEPTH = int(os.environ["DEPTH"])
CNT_W = int(os.environ["CNT_W"])
CAPACITY = DEPTH + 2
IDLE = {"ev_valid": 0, "ev_data": 0, "ev_tag": 0, "out_ready": 0}


class Camera:
    """Valid-only event source: random gaps, never waits. Learns from the
    drop counter which offers were taken."""

    def __init__(self, dut, rng, p_valid):
        self.dut, self.rng, self.p_valid = dut, rng, p_valid
        self.pending = None
        self.dropped_seen = 0
        self.accepted: list[int] = []
        self.offered = 0
        self.n = 0
        self.enabled = True

    def drive(self):
        self.pending = None
        if self.enabled and self.rng.random() < self.p_valid:
            word = pack_event(1000 + self.n, self.n % 128, (self.n // 128) % 128)
            tag = self.n % 16
            self.n += 1
            self.dut.ev_data.value = word
            self.dut.ev_tag.value = tag
            self.pending = (tag << 48) | word
        self.dut.ev_valid.value = int(self.pending is not None)

    def observe(self):
        # The counters update at the edge after the offer, so settle the previous one now.
        dropped = int(self.dut.dropped.value)
        if self.last is not None and dropped == self.dropped_seen:
            self.accepted.append(self.last)
        self.dropped_seen = dropped
        self.last = self.pending
        if self.pending is not None:
            self.offered += 1

    last = None


def output_sink(dut, rng, p_ready):
    s = Sink(dut.out_valid, dut.out_data, dut.out_ready, p_ready, rng)
    s.tags = []
    observe = s.observe

    def observe_with_tag():
        if observe():
            s.got[-1] |= int(dut.out_tag.value) << 48

    s.observe = observe_with_tag
    return s


async def settle(dut, cam, sink, cycles=4 * CAPACITY):
    cam.enabled = False
    await run(dut, [cam, sink], cycles)


@cocotb.test(skip=CNT_W < 32)
async def test_passes_events_in_order_with_gaps_and_back_pressure(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    cam = Camera(dut, rng, p_valid=0.45)
    sink = output_sink(dut, rng, p_ready=0.5)
    await run(dut, [cam, sink], 3000)
    sink.p_ready = 1.0
    await settle(dut, cam, sink)
    assert sink.got == cam.accepted
    assert int(dut.accepted.value) == len(cam.accepted)
    assert int(dut.dropped.value) == cam.offered - len(cam.accepted)
    dut._log.info("offered %d accepted %d dropped %d", cam.offered, len(cam.accepted), int(dut.dropped.value))


@cocotb.test(skip=CNT_W < 32)
async def test_drops_and_counts_when_full(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    cam = Camera(dut, rng, p_valid=1.0)
    sink = output_sink(dut, rng, p_ready=0.0)
    offered = CAPACITY + 22
    await run(dut, [cam, sink], offered)
    await settle(dut, cam, sink, cycles=2)
    assert int(dut.accepted.value) == CAPACITY
    assert int(dut.dropped.value) == offered - CAPACITY
    sink.p_ready = 1.0
    await settle(dut, cam, sink)
    # The first CAPACITY events are kept; everything after is dropped, not stalled.
    assert sink.got == cam.accepted
    assert len(sink.got) == CAPACITY
    assert (sink.got[-1] & ((1 << 48) - 1)) >> 16 == 1000 + CAPACITY - 1


@cocotb.test(skip=CNT_W >= 32)
async def test_drop_counter_saturates(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    cam = Camera(dut, rng, p_valid=1.0)
    sink = output_sink(dut, rng, p_ready=0.0)
    limit = (1 << CNT_W) - 1
    await run(dut, [cam, sink], CAPACITY + 3 * limit)
    await settle(dut, cam, sink, cycles=2)
    assert int(dut.dropped.value) == limit
    assert int(dut.accepted.value) == min(CAPACITY, limit)


@cocotb.test(skip=CNT_W < 32)
async def test_reset_mid_stream_empties_and_clears_counters(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    cam = Camera(dut, rng, p_valid=0.8)
    sink = output_sink(dut, rng, p_ready=0.3)
    await run(dut, [cam, sink], 200)
    await FallingEdge(dut.clk)
    dut.rst.value = 1
    dut.ev_valid.value = 1
    await FallingEdge(dut.clk)
    dut.ev_valid.value = 0
    dut.rst.value = 0
    await ReadOnly()
    assert int(dut.out_valid.value) == 0
    assert int(dut.accepted.value) == 0 and int(dut.dropped.value) == 0
    cam = Camera(dut, rng, p_valid=0.4)
    sink = output_sink(dut, rng, p_ready=0.6)
    await run(dut, [cam, sink], 1000)
    sink.p_ready = 1.0
    await settle(dut, cam, sink)
    assert sink.got == cam.accepted
    assert int(dut.dropped.value) == cam.offered - len(cam.accepted)

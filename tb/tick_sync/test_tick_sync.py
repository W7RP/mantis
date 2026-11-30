from cocotb.triggers import FallingEdge, ReadOnly
from tbutil import Sink, make_rng, pack_event, pack_gyro, run, start

import cocotb

GATE = 409
IDLE = {"gate_q4_12": GATE, "hb_valid": 0, "gyro_valid": 0, "gyro_data": 0, "ev_valid": 0, "ev_data": 0,
        "out_ready": 0}
IS_TICK, GYRO_FAST, T_VALID = 1 << 50, 1 << 49, 1 << 48


def marker(fast: bool, t_valid: bool, t_us: int) -> int:
    return IS_TICK | (GYRO_FAST if fast else 0) | (T_VALID if t_valid else 0) | (t_us << 16)


class Sensors:
    """Valid-only camera, gyro and heartbeat ports with random timing, plus
    the item sequence the ingress must produce from what it accepted."""

    def __init__(self, dut, rng, p_ev, p_hb, p_gyro, gate=GATE):
        self.dut, self.rng = dut, rng
        self.p_ev, self.p_hb, self.p_gyro, self.gate = p_ev, p_hb, p_gyro, gate
        self.expected: list[int] = []
        self.n = 0
        self.t = 0
        self.fast = False
        self.gyro_t = None
        self.dropped_seen = 0
        self.last_ev = None
        self.hb_count = 0
        self.enabled = True
        self.cycle_items: list = []

    def rate(self) -> int:
        r = self.rng.random()
        if r < 0.3:
            return self.rng.choice([self.gate, self.gate + 1, -self.gate, -self.gate - 1, -32768, 32767])
        return self.rng.randint(-2 * self.gate, 2 * self.gate)

    def drive(self):
        d, rng = self.dut, self.rng
        self.t += 1
        ev = self.enabled and rng.random() < self.p_ev
        hb = self.enabled and rng.random() < self.p_hb
        gy = self.enabled and rng.random() < self.p_gyro
        self.cycle_items = []
        if ev:
            word = pack_event(self.t, self.n % 128, (self.n * 7) % 128)
            self.n += 1
            d.ev_data.value = word
            self.cycle_items.append(("ev", word))
        if gy:
            w = (self.rate(), self.rate(), self.rate())
            d.gyro_data.value = pack_gyro(self.t, *w)
            self.cycle_items.append(("gyro", self.t, max(abs(v) for v in w) > self.gate))
        if hb:
            self.cycle_items.append(("hb",))
        d.ev_valid.value = int(ev)
        d.gyro_valid.value = int(gy)
        d.hb_valid.value = int(hb)

    def observe(self):
        # The drop counter shows one edge later whether the last event was taken.
        dropped = int(self.dut.dropped.value)
        if self.last_ev is not None and dropped == self.dropped_seen:
            self.expected.insert(self.last_ev_pos, T_VALID | self.last_ev)
        self.dropped_seen = dropped
        self.last_ev = None
        for item in self.cycle_items:
            if item[0] == "ev":
                self.last_ev, self.last_ev_pos = item[1], len(self.expected)
            elif item[0] == "gyro":
                self.gyro_t = item[1]
                self.fast |= item[2]
            else:
                self.hb_count += 1
                self.expected.append(marker(self.fast, self.gyro_t is not None, self.gyro_t or 0))
                self.fast = False


async def drain(dut, parts, sensors, cycles=400):
    sensors.enabled = False
    await run(dut, parts, cycles)


@cocotb.test()
async def test_events_and_markers_keep_arrival_order(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    sensors = Sensors(dut, rng, p_ev=0.35, p_hb=0.03, p_gyro=0.1)
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 0.6, rng)
    await run(dut, [sensors, sink], 6000)
    sink.p_ready = 1.0
    await drain(dut, [sensors, sink], sensors)
    assert sensors.hb_count > 100
    assert sink.got == sensors.expected
    assert int(dut.ticks.value) == sensors.hb_count


@cocotb.test()
async def test_sample_in_the_heartbeat_cycle_belongs_to_the_closing_tick(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 1.0, rng)
    ev = pack_event(77, 3, 4)
    await FallingEdge(dut.clk)
    dut.ev_valid.value = 1
    dut.ev_data.value = ev
    dut.gyro_valid.value = 1
    dut.gyro_data.value = pack_gyro(500, 0, 0, -(GATE + 1))
    dut.hb_valid.value = 1
    await FallingEdge(dut.clk)
    dut.ev_valid.value = 1
    dut.ev_data.value = pack_event(78, 3, 5)
    dut.gyro_valid.value = 0
    dut.hb_valid.value = 1
    await FallingEdge(dut.clk)
    dut.ev_valid.value = 0
    dut.hb_valid.value = 0
    await run(dut, [sink], 50)
    assert sink.got == [T_VALID | ev, marker(True, True, 500), T_VALID | pack_event(78, 3, 5),
                        marker(False, True, 500)]


@cocotb.test()
async def test_empty_ticks_still_close_and_heartbeats_are_counted(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    sensors = Sensors(dut, rng, p_ev=0.0, p_hb=0.2, p_gyro=0.0)
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 0.5, rng)
    await run(dut, [sensors, sink], 300)
    sink.p_ready = 1.0
    await drain(dut, [sensors, sink], sensors)
    assert sensors.hb_count > 20
    assert sink.got == [marker(False, False, 0)] * sensors.hb_count
    assert int(dut.ticks.value) == sensors.hb_count


@cocotb.test()
async def test_reset_mid_stream_restarts_ticks_cleanly(dut):
    rng = make_rng(dut)
    await start(dut, IDLE)
    sensors = Sensors(dut, rng, p_ev=0.5, p_hb=0.05, p_gyro=0.2)
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 0.3, rng)
    await run(dut, [sensors, sink], 500)
    await FallingEdge(dut.clk)
    dut.rst.value = 1
    await FallingEdge(dut.clk)
    dut.rst.value = 0
    for name in ("ev_valid", "hb_valid", "gyro_valid"):
        getattr(dut, name).value = 0
    await ReadOnly()
    assert int(dut.out_valid.value) == 0 and int(dut.ticks.value) == 0
    sensors = Sensors(dut, rng, p_ev=0.35, p_hb=0.03, p_gyro=0.1)
    sink = Sink(dut.out_valid, dut.out_data, dut.out_ready, 0.6, rng)
    await run(dut, [sensors, sink], 3000)
    sink.p_ready = 1.0
    await drain(dut, [sensors, sink], sensors)
    assert sink.got == sensors.expected

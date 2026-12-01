"""control_fsm: start-up brake, alarm latch, source timeouts (R9), and a
cycle-by-cycle comparison with a reference on random streams."""

import os
from dataclasses import dataclass, field

from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly
from tbutil import make_rng, start

import cocotb

TIMEOUT = int(os.environ["TIMEOUT"])
REAL_TIMEOUT = 999_000
R9_BOUND_CYCLES = 1_000_000
HB_PERIOD = 200_000
GYRO_PERIOD = 100_000
ACT_CRUISE, ACT_BRAKE = 0, 1
SHORT = TIMEOUT != REAL_TIMEOUT


def decision_word(alarm: int, newest_t_us: int, side: int = 0, count: int = 0) -> int:
    """decision_t: alarm[98], side[97:96], gate[95], count[94:74], left[73:53], right[52:32], newest_t_us[31:0]."""
    return (alarm << 98) | (side << 96) | (count << 74) | (newest_t_us & 0xFFFF_FFFF)


def action(dut) -> int:
    return (int(dut.cmd_data.value) >> 32) & 0x7


def cmd_t_us(dut) -> int:
    return int(dut.cmd_data.value) & 0xFFFF_FFFF


def faults(dut) -> tuple[int, int]:
    f = int(dut.fault.value)
    return (f >> 1) & 1, f & 1


IDLE = {"hb_valid": 0, "gyro_valid": 0, "dec_valid": 0, "dec_data": 0}


class Pulses:
    """Records every cmd_valid with its cycle while the test clocks the design."""

    def __init__(self, dut):
        self.dut = dut
        self.cycle = 0
        self.changes: list[tuple[int, int, int]] = []

    async def cycles(self, n: int, hb: bool = False, gyro: bool = False, dec: int | None = None) -> None:
        """Clock n cycles; the optional inputs pulse in the first of them only."""
        for i in range(n):
            await FallingEdge(self.dut.clk)
            first = i == 0
            self.dut.hb_valid.value = int(hb and first)
            self.dut.gyro_valid.value = int(gyro and first)
            self.dut.dec_valid.value = int(dec is not None and first)
            self.dut.dec_data.value = dec if dec is not None and first else 0
            await ReadOnly()
            self.cycle += 1
            if int(self.dut.cmd_valid.value):
                self.changes.append((self.cycle, action(self.dut), cmd_t_us(self.dut)))

    async def quiet(self, n: int) -> None:
        """n idle cycles without a Python call per cycle; the action must not change."""
        if n <= 0:
            return
        await FallingEdge(self.dut.clk)
        for name, value in IDLE.items():
            getattr(self.dut, name).value = value
        await ReadOnly()
        before = action(self.dut)
        await ClockCycles(self.dut.clk, n)
        await ReadOnly()
        self.cycle += n
        assert action(self.dut) == before, f"action changed during {n} quiet cycles"


async def reset(dut) -> None:
    await FallingEdge(dut.clk)
    for name, value in IDLE.items():
        getattr(dut, name).value = value
    dut.rst.value = 1
    await FallingEdge(dut.clk)
    dut.rst.value = 0


async def cruising(dut) -> Pulses:
    await start(dut, IDLE)
    p = Pulses(dut)
    await p.cycles(5, hb=True)
    await p.cycles(5, gyro=True)
    assert action(dut) == ACT_CRUISE
    return p


@cocotb.test(skip=SHORT)
async def test_brakes_after_reset_until_sources_seen(dut):
    make_rng(dut)
    await start(dut, IDLE)
    p = Pulses(dut)
    await ReadOnly()
    assert action(dut) == ACT_BRAKE and int(dut.cmd_valid.value) == 0
    # Heartbeats alone never release the brake.
    for _ in range(3):
        await p.cycles(10, hb=True)
        await p.quiet(HB_PERIOD - 10)
    assert action(dut) == ACT_BRAKE and p.changes == []
    gyro_at = p.cycle + 1
    await p.cycles(3, gyro=True)
    assert p.changes and p.changes[0][1] == ACT_CRUISE, p.changes
    assert p.changes[0][0] == gyro_at + 1, "CRUISE should be registered at the gyro sample's edge"

    # A source never seen since reset times out like one that stopped.
    await reset(dut)
    p = Pulses(dut)
    await p.cycles(1, hb=True)
    for _ in range(6):
        await p.quiet(HB_PERIOD - 1)
        await p.cycles(1, hb=True)
    assert action(dut) == ACT_BRAKE and faults(dut) == (0, 1), faults(dut)
    assert p.changes == []
    dut._log.info("no gyro after reset: gyro fault set, BRAKE held throughout")


async def stop_source(dut, stop_hb: bool) -> int:
    """Cruise, then let one source fall silent; return cycles from its last sample to cmd_valid."""
    p = await cruising(dut)
    last = {"hb": p.cycle - 9, "gyro": p.cycle - 4}
    t = 0
    # Keep both sources alive for a while, then stop one; the other keeps going.
    while t < 3 * HB_PERIOD:
        await p.quiet(GYRO_PERIOD - 1)
        hb = (t // GYRO_PERIOD) % 2 == 1
        await p.cycles(1, hb=hb, gyro=True)
        t += GYRO_PERIOD
        last["gyro"] = p.cycle
        if hb:
            last["hb"] = p.cycle
    assert action(dut) == ACT_CRUISE and p.changes[-1][1] == ACT_CRUISE
    stopped = "hb" if stop_hb else "gyro"
    other_period = GYRO_PERIOD if stop_hb else HB_PERIOD
    # Run to just before the timeout with the other source alive: still cruising.
    while p.cycle - last[stopped] + other_period < REAL_TIMEOUT - 1:
        await p.quiet(other_period - 1)
        await p.cycles(1, hb=not stop_hb, gyro=stop_hb)
    await p.quiet(REAL_TIMEOUT - 1 - (p.cycle - last[stopped]))
    assert action(dut) == ACT_CRUISE and faults(dut) == (0, 0), "braked before the timeout"
    await p.cycles(5)
    braked = [c for c in p.changes if c[1] == ACT_BRAKE]
    assert braked, "no BRAKE after the timeout"
    latency = braked[0][0] - last[stopped]
    want = (1, 0) if stop_hb else (0, 1)
    assert faults(dut) == want, faults(dut)
    return latency


@cocotb.test(skip=SHORT)
async def test_brakes_when_heartbeat_stops(dut):
    """R9: BRAKE within 1,000,000 cycles of the last camera heartbeat."""
    make_rng(dut)
    latency = await stop_source(dut, stop_hb=True)
    dut._log.info("R9 heartbeat stop: cmd_valid BRAKE %d cycles after the last heartbeat", latency)
    print(f"\nR9 HEARTBEAT STOP latency {latency} cycles (bound {R9_BOUND_CYCLES})", flush=True)
    assert latency <= R9_BOUND_CYCLES


@cocotb.test(skip=SHORT)
async def test_brakes_when_gyro_stops(dut):
    """R9: BRAKE within 1,000,000 cycles of the last gyro sample."""
    make_rng(dut)
    latency = await stop_source(dut, stop_hb=False)
    print(f"\nR9 GYRO STOP latency {latency} cycles (bound {R9_BOUND_CYCLES})", flush=True)
    assert latency <= R9_BOUND_CYCLES


@cocotb.test(skip=SHORT)
async def test_event_silence_with_live_heartbeats_keeps_cruising(dut):
    """A 30 ms stretch of decisions with no alarm and no events (as after an
    18 ms burst of lost event messages) is not a fault: heartbeats and gyro
    samples keep coming, so the command stays CRUISE."""
    make_rng(dut)
    p = await cruising(dut)
    for tick in range(15):
        await p.quiet(GYRO_PERIOD - 1)
        await p.cycles(1, gyro=True)
        await p.quiet(GYRO_PERIOD - 20)
        await p.cycles(1, hb=True, gyro=True)
        await p.cycles(18, dec=decision_word(0, 1000))
    assert action(dut) == ACT_CRUISE and faults(dut) == (0, 0)
    assert [c[1] for c in p.changes] == [ACT_CRUISE]


@cocotb.test(skip=SHORT)
async def test_alarm_latches_brake_after_events_fade(dut):
    """An alarm brakes at once; when the alarm clears (a stopped drone sees no
    events) the command stays BRAKE, and a later fault does not pulse it again."""
    make_rng(dut)
    p = await cruising(dut)
    await p.cycles(3, dec=decision_word(0, 111))
    await p.cycles(3, dec=decision_word(1, 0x1234_5678))
    assert p.changes[-1][1:] == (ACT_BRAKE, 0x1234_5678), p.changes
    n_changes = len(p.changes)
    # 20 ms of heartbeats, gyro samples and decisions without an alarm.
    for _ in range(10):
        await p.cycles(1, hb=True, gyro=True)
        await p.cycles(1, dec=decision_word(0, 0x1234_5678))
        await p.quiet(GYRO_PERIOD - 2)
        await p.cycles(1, gyro=True)
        await p.quiet(GYRO_PERIOD - 1)
    assert action(dut) == ACT_BRAKE and len(p.changes) == n_changes
    await p.quiet(REAL_TIMEOUT + 10)
    assert action(dut) == ACT_BRAKE and faults(dut) == (1, 1) and len(p.changes) == n_changes


@cocotb.test(skip=SHORT)
async def test_reset_mid_stream_clears_fault_and_latch(dut):
    make_rng(dut)
    p = await cruising(dut)
    await p.cycles(2, dec=decision_word(1, 7))
    await p.quiet(REAL_TIMEOUT + 2)
    assert faults(dut) == (1, 1) and action(dut) == ACT_BRAKE
    await reset(dut)
    await ReadOnly()
    assert faults(dut) == (0, 0) and action(dut) == ACT_BRAKE and int(dut.cmd_valid.value) == 0
    p = Pulses(dut)
    await p.cycles(2, hb=True, gyro=True)
    assert action(dut) == ACT_CRUISE


@dataclass
class Reference:
    """The control_fsm rules, one call per clock edge with that edge's inputs."""

    timeout: int
    state: str = "start"
    cam: int = 0
    gyro: int = 0
    hb_seen: bool = False
    gyro_seen: bool = False
    fault: list = field(default_factory=lambda: [0, 0])
    newest: int = 0
    cmd: tuple = (ACT_BRAKE, 0)
    cmd_valid: int = 0

    def edge(self, hb: int, gy: int, dv: int, alarm: int, newest_in: int) -> None:
        cam_exp, gyro_exp = self.cam == self.timeout, self.gyro == self.timeout
        seen = (self.hb_seen or hb) and (self.gyro_seen or gy)
        alarm_now = dv and alarm
        nxt = self.state
        if self.state != "fault" and (cam_exp or gyro_exp):
            nxt = "fault"
        elif self.state in ("start", "cruise") and alarm_now:
            nxt = "brake"
        elif self.state == "start" and seen:
            nxt = "cruise"
        act = ACT_CRUISE if nxt == "cruise" else ACT_BRAKE
        newest_eff = newest_in if dv else self.newest
        self.cam = 0 if hb else (self.cam if cam_exp else self.cam + 1)
        self.gyro = 0 if gy else (self.gyro if gyro_exp else self.gyro + 1)
        self.hb_seen |= bool(hb)
        self.gyro_seen |= bool(gy)
        self.fault = [self.fault[0] | cam_exp, self.fault[1] | gyro_exp]
        if dv:
            self.newest = newest_in
        self.cmd_valid = int(act != self.cmd[0])
        if act != self.cmd[0]:
            self.cmd = (act, newest_eff)
        self.state = nxt


@cocotb.test(skip=not SHORT)
async def test_matches_reference_on_random_streams(dut):
    """Random heartbeats, gyro samples and decisions, with silences on either
    side of the (shortened) timeout and resets mid-stream, against the reference."""
    rng = make_rng(dut)
    await start(dut, IDLE)
    ref = Reference(TIMEOUT)
    # start() releases reset at a falling edge, so one idle rising edge comes
    # before the loop's first one.
    ref.edge(0, 0, 0, 0, 0)
    checked = 0
    seen_states = {ref.state}
    for segment in range(200):
        p_hb = rng.choice([0.0, 0.002, 0.01, 0.05])
        p_gy = rng.choice([0.0, 0.004, 0.02, 0.1])
        p_dec = rng.choice([0.0, 0.01, 0.05])
        p_alarm = rng.choice([0.0, 0.02, 0.3])
        reset_at_end = rng.random() < 0.3
        n = rng.randint(500, 4 * TIMEOUT)
        for i in range(n + int(reset_at_end)):
            # Inputs set after a falling edge are sampled at the next rising
            # edge; all outputs are registered, so in the read-only phase they
            # show every earlier edge and none of these inputs yet.
            await FallingEdge(dut.clk)
            resetting = i == n
            hb, gy = int(rng.random() < p_hb), int(rng.random() < p_gy)
            dv, alarm = int(rng.random() < p_dec), int(rng.random() < p_alarm)
            newest = rng.getrandbits(32)
            if resetting:
                hb = gy = dv = 0
            dut.rst.value = int(resetting)
            dut.hb_valid.value = hb
            dut.gyro_valid.value = gy
            dut.dec_valid.value = dv
            dut.dec_data.value = decision_word(alarm, newest)
            await ReadOnly()
            got = (int(dut.cmd_valid.value), action(dut), cmd_t_us(dut), faults(dut))
            want = (ref.cmd_valid, ref.cmd[0], ref.cmd[1], tuple(ref.fault))
            assert got == want, f"segment {segment} cycle {i}: got {got}, want {want}, ref state {ref.state}"
            checked += 1
            if resetting:
                ref = Reference(TIMEOUT)
            else:
                ref.edge(hb, gy, dv, alarm, newest)
            seen_states.add(ref.state)
    dut._log.info("compared %d cycles, states reached %s", checked, sorted(seen_states))
    print(f"\nREFERENCE COMPARISON {checked} cycles, states {sorted(seen_states)}", flush=True)
    assert seen_states == {"start", "cruise", "brake", "fault"}

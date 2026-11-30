"""Shared cocotb helpers: clock, reset, seeded randomness and valid/ready streams.

Every test drives inputs just after the falling edge and samples handshakes in
the read-only phase before the next rising edge, so a transfer is recorded
exactly when the design sees valid and ready high together at that edge.
"""

from __future__ import annotations

import random
from collections import deque
from collections.abc import Callable, Iterable

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, ReadOnly

CLK_PERIOD_NS = 10


def make_rng(dut) -> random.Random:
    seed = cocotb.RANDOM_SEED
    dut._log.info("seed %d (set RANDOM_SEED to repeat)", seed)
    return random.Random(seed)


async def start(dut, idle: dict | None = None) -> None:
    """Start the clock, set inputs idle and hold reset for two cycles."""
    cocotb.start_soon(Clock(dut.clk, CLK_PERIOD_NS, unit="ns").start())
    for name, value in (idle or {}).items():
        getattr(dut, name).value = value
    dut.rst.value = 1
    await FallingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst.value = 0


class Source:
    """Drives a valid/ready (or valid-only) input with random gaps.

    p_valid is the chance of offering a word in a cycle when one is waiting.
    A word, once offered, is held until it is taken (the stream rule).
    """

    def __init__(self, valid, data, ready=None, p_valid: float = 0.5, rng: random.Random | None = None):
        self.valid, self.data, self.ready = valid, data, ready
        self.p_valid = p_valid
        self.rng = rng or random.Random(0)
        self.queue: deque[int] = deque()
        self.offered = False
        self.sent: list[int] = []

    def extend(self, words: Iterable[int]) -> None:
        self.queue.extend(words)

    def drive(self) -> None:
        if not self.offered and self.queue and self.rng.random() < self.p_valid:
            self.offered = True
            self.data.value = self.queue[0]
        self.valid.value = int(self.offered)

    def observe(self) -> bool:
        """Call in ReadOnly; returns True if a word was taken at this edge."""
        if not self.offered:
            return False
        if self.ready is not None and not int(self.ready.value):
            return False
        self.sent.append(self.queue.popleft())
        self.offered = False
        return True

    @property
    def idle(self) -> bool:
        return not self.queue and not self.offered

    def flush(self) -> None:
        self.queue.clear()
        self.offered = False
        self.valid.value = 0


class Sink:
    """Collects a valid/ready output with random back-pressure."""

    def __init__(self, valid, data, ready, p_ready: float = 0.5, rng: random.Random | None = None):
        self.valid, self.data, self.ready = valid, data, ready
        self.p_ready = p_ready
        self.rng = rng or random.Random(1)
        self.got: list[int] = []

    def drive(self) -> None:
        self.ready.value = int(self.rng.random() < self.p_ready)

    def observe(self) -> bool:
        if int(self.valid.value) and int(self.ready.value):
            self.got.append(int(self.data.value))
            return True
        return False


async def run(dut, parts: list, cycles: int, until: Callable[[], bool] | None = None) -> int:
    """Clock the parts (anything with drive() and observe()) until `until` holds or cycles run out."""
    for n in range(cycles):
        await FallingEdge(dut.clk)
        for p in parts:
            p.drive()
        await ReadOnly()
        for p in parts:
            p.observe()
        if until is not None and until():
            return n + 1
    return cycles


def pack_event(t_us: int, x: int, y: int, pol: int = 1) -> int:
    """event_t: t_us[47:16], y[15:9], x[8:2], pol[1], reserved[0]."""
    return ((t_us & 0xFFFF_FFFF) << 16) | ((y & 0x7F) << 9) | ((x & 0x7F) << 2) | ((pol & 1) << 1)


def unpack_event(word: int) -> tuple[int, int, int, int]:
    return (word >> 16) & 0xFFFF_FFFF, (word >> 2) & 0x7F, (word >> 9) & 0x7F, (word >> 1) & 1


def pack_gyro(t_us: int, wx: int, wy: int, wz: int) -> int:
    """gyro_t: t_us[79:48], then signed Q4.12 wx, wy, wz."""
    m = 0xFFFF
    return ((t_us & 0xFFFF_FFFF) << 48) | ((wx & m) << 32) | ((wy & m) << 16) | (wz & m)


def signed(value: int, bits: int) -> int:
    value &= (1 << bits) - 1
    return value - (1 << bits) if value >> (bits - 1) else value

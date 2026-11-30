"""Memory and operations per event of each detector, estimated from its parameters.

These are counts from the model's structure, not synthesis results. A map is
one word per pixel, stored in block RAM; window registers hold one count per
tick. Usage: python -m model.cost
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from model.fixed import MAP_BITS, MAP_UNIT_US, STALE_UNITS
from model.neighbours import SENSOR_PX
from model.params import BASELINE, RATE_GROWTH, TTC

PIXELS = SENSOR_PX * SENSOR_PX
# Timestamp plus the valid bit (model/fixed.py).
WORD_BITS = MAP_BITS + 1
# A 36 Kb block RAM holds 2048 words of up to 18 bits.
BRAM36_WORDS_18BIT = 2048
BRAM_PORTS = 2
CLOCK_HZ = 100_000_000
COUNT_BITS = 16
R3_P99_EVPS = 2.69e6
PEAK_EVPS = 6.24e6

FILTER_OPS = {"map reads": 8, "map writes": 1, "add/sub": 8, "compare": 8}


@dataclass(frozen=True)
class Cost:
    name: str
    maps: int
    window_bits: int
    per_event: dict[str, int]
    per_tick: dict[str, int]

    @property
    def bram36(self) -> int:
        return self.maps * math.ceil(PIXELS / BRAM36_WORDS_18BIT)

    @property
    def map_bits(self) -> int:
        return self.maps * PIXELS * WORD_BITS

    @property
    def port_cycles(self) -> int:
        """Block RAM port cycles per event (reads and the write), filter and detector maps in parallel."""
        filter_access = FILTER_OPS["map reads"] + FILTER_OPS["map writes"]
        detector_access = self.per_event.get("map reads", 0) + self.per_event.get("map writes", 0) - filter_access
        return max(math.ceil(filter_access / BRAM_PORTS), math.ceil(detector_access / BRAM_PORTS))


def _merge(*parts: dict[str, int]) -> dict[str, int]:
    out: dict[str, int] = {}
    for p in parts:
        for k, v in p.items():
            out[k] = out.get(k, 0) + v
    return out


def costs() -> list[Cost]:
    side = {"compare": 2, "increment": 2}
    return [
        Cost(
            "baseline (total rate)",
            maps=1,
            window_bits=3 * BASELINE.window_ticks * COUNT_BITS,
            per_event=_merge(FILTER_OPS, {"increment": 1, "compare": 1}, side),
            per_tick={"add/sub": 6, "compare": 3},
        ),
        Cost(
            "A: rate growth",
            maps=1,
            window_bits=(RATE_GROWTH.fast_ticks * 3 + RATE_GROWTH.slow_ticks) * COUNT_BITS,
            per_event=_merge(FILTER_OPS, {"compare": 3, "increment": 1}, side),
            # Fast/slow windows, then fast * slow_ticks >= ratio * slow * fast_ticks with constant multipliers.
            per_tick={"add/sub": 8, "multiply": 2, "compare": 4},
        ),
        Cost(
            "B: time-surface TTC",
            maps=2,
            window_bits=3 * TTC.window_ticks * COUNT_BITS,
            per_event=_merge(
                FILTER_OPS,
                {"map reads": 4, "map writes": 1, "add/sub": 5, "compare": 6 + 2 + 3, "multiply": 2},
                {"increment": 1},
                side,
            ),
            per_tick={"add/sub": 6, "compare": 3},
        ),
    ]


def main() -> int:
    print("Estimated cost per detector (structure counts, not synthesis)")
    print(f"maps are {SENSOR_PX} x {SENSOR_PX} x {WORD_BITS} bit (timestamp and valid bit); "
          f"block RAM as 2048 x 18 per 36 Kb; {BRAM_PORTS} ports")
    print(f"{'detector':24s} {'maps':>4} {'map Kib':>7} {'BRAM36':>6} {'window bits':>11}  per event  |  per tick")
    for c in costs():
        ev = ", ".join(f"{k} {v}" for k, v in c.per_event.items())
        tk = ", ".join(f"{k} {v}" for k, v in c.per_tick.items())
        print(f"{c.name:24s} {c.maps:4d} {c.map_bits // 1024:7d} {c.bram36:6d} {c.window_bits:11d}  {ev}  |  {tk}")
    print()
    print("Cycle budget per event at 100 MHz")
    for label, rate in (("R3 p99", R3_P99_EVPS), ("peak", PEAK_EVPS)):
        print(f"  {label}: {rate / 1e6:.2f} M events/s leaves {CLOCK_HZ / rate:.0f} cycles per event")
    for c in costs():
        print(f"  {c.name}: {c.port_cycles} map port cycles per event")
    stale_s = STALE_UNITS * MAP_UNIT_US / 1e6
    sweep_rate = 2 * PIXELS / (stale_s / 2)
    share = 100 * sweep_rate / (BRAM_PORTS * CLOCK_HZ)
    print(f"  sweeper: a read and a write per pixel, every {stale_s / 2:.2f} s (half the {stale_s:.2f} s stale age), "
          f"{sweep_rate:.0f} port cycles per second per map, {share:.3f} % of them")
    print("xc7a35t has 50 BRAM36 and 90 DSP48 slices")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

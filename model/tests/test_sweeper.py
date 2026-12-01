import numpy as np
import pytest

from model.fixed import AGE_INVALID, MAP_UNIT_US, STALE_UNITS
from model.sweeper import PASS_SPAN_UNITS, SweptMap

ENTRIES = 64


def ideal_age(writes: dict[int, int], addr: int, t_us: int) -> int:
    """The fixed model's rule on unwrapped time: valid while younger than STALE_UNITS."""
    if addr not in writes:
        return AGE_INVALID
    age = (t_us >> 5) - (writes[addr] >> 5)
    return age if age < STALE_UNITS else AGE_INVALID


def random_run(seed: int, sweep_steps_max: int, items: int = 4000) -> SweptMap:
    rng = np.random.default_rng(seed)
    m = SweptMap(ENTRIES)
    writes: dict[int, int] = {}
    # Unwrapped microseconds, starting 3 s before the 32-bit wrap.
    t = 2**32 - 3_000_000
    for _ in range(items):
        r = rng.random()
        if r < 0.02:
            t += int(rng.integers(30_000, 3_500_000))
        elif r < 0.04:
            t += int(rng.integers(STALE_UNITS * MAP_UNIT_US - 64, STALE_UNITS * MAP_UNIT_US + 64))
        else:
            t += int(rng.integers(0, 3000))
        for _ in range(int(rng.integers(0, sweep_steps_max + 1))):
            m.sweep_step()
        if rng.random() < 0.2:
            # A tick marker carries the last gyro time, which may trail the newest event.
            m.take_time((t - int(rng.integers(0, 2000))) % 2**32)
            continue
        m.take_time(t % 2**32)
        for addr in rng.integers(0, ENTRIES, 4):
            assert m.read(int(addr), t % 2**32) == ideal_age(writes, int(addr), t), (seed, t, addr)
        addr = int(rng.integers(0, ENTRIES))
        m.write(addr, t % 2**32)
        writes[addr] = t
    return m


@pytest.mark.parametrize("seed", range(6))
def test_swept_map_reads_match_the_ideal_rule_with_a_busy_sweeper(seed):
    random_run(seed, sweep_steps_max=ENTRIES // 4)


@pytest.mark.parametrize("seed", range(6))
def test_swept_map_reads_match_the_ideal_rule_with_a_starved_sweeper(seed):
    m = random_run(100 + seed, sweep_steps_max=1)
    assert m.forced_passes > 0


def test_entry_turns_invalid_exactly_at_the_stale_age():
    m = SweptMap(ENTRIES)
    m.take_time(0)
    m.write(3, 0)
    for t_units in (STALE_UNITS - 1, STALE_UNITS):
        m.take_time(t_units * MAP_UNIT_US)
    assert m.read(3, (STALE_UNITS - 1) * MAP_UNIT_US) == STALE_UNITS - 1
    assert m.read(3, STALE_UNITS * MAP_UNIT_US) == AGE_INVALID


def test_silence_of_one_16_bit_period_does_not_alias():
    m = SweptMap(ENTRIES)
    m.take_time(1000)
    m.write(5, 1000)
    # Exactly 2^16 units later the 16-bit age is 0; the forced pass must have cleared it.
    late = 1000 + 2**16 * MAP_UNIT_US
    m.take_time(late)
    assert m.read(5, late) == AGE_INVALID
    assert m.forced_passes == 1


def test_short_silence_keeps_young_entries():
    m = SweptMap(ENTRIES)
    m.take_time(0)
    m.write(7, 0)
    later = 2 * PASS_SPAN_UNITS * MAP_UNIT_US
    m.take_time(later)
    assert m.forced_passes == 1
    assert m.read(7, later) == 2 * PASS_SPAN_UNITS

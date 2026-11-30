"""Fixed-point formats shared by the fixed-point model and the RTL testbenches.

Every integer format the detector uses is defined here once, so the bit-exact
comparison in Phase 4 rests on one definition.

- Map timestamp: unsigned 16 bits, one unit = 2^MAP_SHIFT us = 32 us. It is
  bits [20:5] of `t_us`, so it wraps every 2^21 us (about 2.1 s). Ages are
  differences modulo 2^16. Each map word also has a valid bit (bit 16 of the
  18-bit block RAM word), cleared at reset, set on write, and cleared by a
  sweeper once the entry's age reaches STALE_UNITS (about 1.05 s). Without it
  a pixel silent for over 2.1 s would alias to a random young age, and an
  unwritten pixel would read as time 0. An invalid entry reads as AGE_INVALID,
  older than every threshold.
- Centred coordinate: signed 8 bits, in half pixels: 2 * x - 127, odd values
  from -127 to 127, so the image centre (63.5, 63.5) is exactly 0.
- Event time to contact: signed, in units of MAP_UNIT_US / 2 = 16 us, from
  age (map units) times centred coordinate (half pixels). Ages above the
  age limit are dropped first, so with the limit at 7,812 units the sum of
  two products is at most 2 x 7,812 x 127 = 1,984,248 in magnitude: 22 signed
  bits (TTC_BITS).
- Gyro: signed Q4.12 rad/s (docs/ARCHITECTURE.md).
"""

from __future__ import annotations

import numpy as np

MAP_BITS = 16
MAP_SHIFT = 5
MAP_UNIT_US = 1 << MAP_SHIFT
MAP_MASK = (1 << MAP_BITS) - 1
STALE_UNITS = 1 << (MAP_BITS - 1)
AGE_INVALID = MAP_MASK
COORD_BITS = 8
TTC_BITS = 22
TTC_UNIT_US = MAP_UNIT_US / 2
Q4_12_SCALE = 4096


def map_units(t_us: np.ndarray) -> np.ndarray:
    """Time in map units; the map stores the low MAP_BITS bits."""
    return np.asarray(t_us, np.int64) >> MAP_SHIFT


def map_time(t_us: np.ndarray) -> np.ndarray:
    """The 16-bit map timestamp of a 32-bit `t_us`."""
    return map_units(t_us) & MAP_MASK


def map_age(now: np.ndarray, stored: np.ndarray) -> np.ndarray:
    """Age in map units, modulo 2^16."""
    return (np.asarray(now, np.int64) - np.asarray(stored, np.int64)) & MAP_MASK


def centred(coord: np.ndarray) -> np.ndarray:
    """Pixel index to the signed half-pixel offset from the image centre."""
    return 2 * np.asarray(coord, np.int64) - 127


def us_to_map_units(us: float) -> int:
    """A duration threshold in map units, rounded down.

    Ages are counted on the 32 us grid, so `age <= us_to_map_units(us)` can still
    pass a true age up to MAP_UNIT_US - 1 longer than `us`.
    """
    return int(us // MAP_UNIT_US)


def s_to_ttc_units(seconds: float) -> int:
    return int(round(seconds * 1e6 / TTC_UNIT_US))


def radps_to_q4_12(radps: float) -> int:
    """A rate threshold in Q4.12, rounded down; compare with > to match `|w| > radps`."""
    return int(np.floor(radps * Q4_12_SCALE))

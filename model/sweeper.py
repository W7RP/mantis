"""Reference for the map sweeper the RTL builds (decision 31).

The fixed-point model reads a map entry as valid only while its true age is
under STALE_UNITS. A 16-bit stamp cannot tell an entry 2^16 units old from a
new one, so hardware must clear every entry after it turns stale and before
its age reaches 2^16. `SweptMap` does that the way `pixel_age_map.sv` does,
one entry at a time, and the tests check that its reads always equal the
ideal rule, whatever the schedule of sweep steps between items.

Stream time is the newest time carried by any item the map has taken: an
event, or a tick marker with the last gyro time. It never moves back. Items
arrive in time order, so no later read is older than the sweeper's time, and
clearing an entry that is stale at the sweeper's time never hides one that a
later read would see as valid.

The sweeper visits one entry per idle cycle and clears it when
`age + offset >= STALE_UNITS`. A pass (all entries once) may not span more
than PASS_SPAN_UNITS of stream time. An item that would break that waits
while a full pass runs with offset d, the time the item moves stream time on
(saturated at STALE_UNITS), and then stream time takes the step. So every
valid entry stays under STALE_UNITS + 2 x PASS_SPAN_UNITS old, its 16-bit age
is exact, and a jump of any length after a silence clears exactly the
entries that turn stale.
"""

from __future__ import annotations

import numpy as np

from model.fixed import AGE_INVALID, MAP_MASK, MAP_SHIFT, STALE_UNITS

UNIT_BITS = 32 - MAP_SHIFT
UNIT_MASK = (1 << UNIT_BITS) - 1
PASS_SPAN_UNITS = 1 << 10


class SweptMap:
    """A map of 16-bit stamps with valid bits and the RTL's sweeper."""

    def __init__(self, entries: int) -> None:
        self.valid = np.zeros(entries, bool)
        self.stamp = np.zeros(entries, np.int64)
        self.now = 0
        self.pass_start = 0
        self.known = False
        self.ptr = 0
        self.forced_passes = 0

    def _check(self, addr: int, offset: int) -> None:
        age = (self.now - self.stamp[addr]) & MAP_MASK
        if self.valid[addr] and age + offset >= STALE_UNITS:
            self.valid[addr] = False

    def sweep_step(self) -> None:
        """One background step, as on an idle cycle."""
        self._check(self.ptr, 0)
        self.ptr += 1
        if self.ptr == self.valid.size:
            self.ptr = 0
            self.pass_start = self.now

    def take_time(self, t_us: int) -> None:
        """Move stream time to an item's time before the item is used."""
        t = (int(t_us) >> MAP_SHIFT) & UNIT_MASK
        if not self.known:
            self.now = self.pass_start = t
            self.known = True
            return
        step = (t - self.now) & UNIT_MASK
        if step >> (UNIT_BITS - 1):
            step = 0
        used = (self.now - self.pass_start) & UNIT_MASK
        if used + step >= PASS_SPAN_UNITS:
            offset = min(step, STALE_UNITS)
            for addr in range(self.valid.size):
                self._check(addr, offset)
            self.forced_passes += 1
            self.ptr = 0
            self.now = (self.now + step) & UNIT_MASK
            self.pass_start = self.now
        else:
            self.now = (self.now + step) & UNIT_MASK

    def read(self, addr: int, t_us: int) -> int:
        """Age in map units at time t_us, or AGE_INVALID."""
        age = ((int(t_us) >> MAP_SHIFT) - int(self.stamp[addr])) & MAP_MASK
        return age if self.valid[addr] and age < STALE_UNITS else AGE_INVALID

    def write(self, addr: int, t_us: int) -> None:
        self.valid[addr] = True
        self.stamp[addr] = (int(t_us) >> MAP_SHIFT) & MAP_MASK

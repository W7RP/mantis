"""Per-pixel "latest earlier event" lookups, vectorised over a whole run.

A detector that keeps a map of the last event time at every pixel reads, for
event i, what the map held just before event i was written. That is the
latest event j < i at the pixel in question. Doing this with a sort and a
binary search gives exactly the sequential map's answer without a Python loop.
"""

from __future__ import annotations

import numpy as np

SENSOR_PX = 128
NONE = -1


class PriorLookup:
    """Latest earlier event at a given pixel, for every event of a stream."""

    def __init__(self, x: np.ndarray, y: np.ndarray) -> None:
        self._n = int(x.size)
        self._x = np.asarray(x, np.int64)
        self._y = np.asarray(y, np.int64)
        order = np.arange(self._n, dtype=np.int64)
        self._keys = np.sort((self._y * SENSOR_PX + self._x) * self._n + order)

    def on_sensor(self, dx: int, dy: int) -> np.ndarray:
        qx, qy = self._x + dx, self._y + dy
        return (qx >= 0) & (qx < SENSOR_PX) & (qy >= 0) & (qy < SENSOR_PX)

    def at_offset(self, dx: int, dy: int) -> np.ndarray:
        """Index of the latest event before each event at (x + dx, y + dy); NONE if none or off the sensor."""
        n = self._n
        inside = self.on_sensor(dx, dy)
        qpix = (self._y + dy) * SENSOR_PX + (self._x + dx)
        pos = np.searchsorted(self._keys, qpix * n + np.arange(n, dtype=np.int64)) - 1
        found = pos >= 0
        hit = np.where(found, self._keys[np.maximum(pos, 0)], -1)
        ok = inside & found & (hit // max(n, 1) == qpix)
        return np.where(ok, hit % max(n, 1), NONE)


NEIGHBOURS_8 = tuple((dx, dy) for dy in (-1, 0, 1) for dx in (-1, 0, 1) if (dx, dy) != (0, 0))

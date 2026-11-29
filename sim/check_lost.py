"""Count lost, duplicated or reordered messages in each recording, per topic.

The event topic is best-effort, so losses are expected under load; this makes
them visible instead of assuming none. Prints a line per recording and topic
and the totals. Exits 0 either way: losses are a measurement, not an error.

Usage: python -m sim.check_lost sim/recordings/*/
"""

from __future__ import annotations

import sys
from pathlib import Path

from sim.recording import PERIOD_NS, gaps, load


def main(argv: list[str] | None = None) -> int:
    paths = sorted(Path(p) for p in (argv if argv is not None else sys.argv[1:]))
    if not paths:
        print("usage: python -m sim.check_lost RECORDING_DIR...", file=sys.stderr)
        return 2
    totals = {topic: [0, 0, 0] for topic in PERIOD_NS}
    for path in paths:
        result = gaps(load(path))
        for topic, g in result.items():
            t = totals[topic]
            t[0] += g.expected
            t[1] += g.missing
            t[2] += g.duplicate_or_reordered
            flag = "LOST" if g.missing or g.duplicate_or_reordered else "ok"
            print(f"{path.name:36s} {topic:32s} expected {g.expected:6d} missing {g.missing:4d} "
                  f"reordered {g.duplicate_or_reordered:3d} largest gap {g.largest_gap_ns / 1e6:4.0f} ms  {flag}")
    print()
    for topic, (expected, missing, reordered) in totals.items():
        print(f"total {topic:32s} expected {expected:8d} missing {missing:5d} ({100 * missing / expected:.4f} %) reordered {reordered}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

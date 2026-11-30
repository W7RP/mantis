"""Count lost, duplicated or reordered messages in each recording, per topic.

The event topic is best-effort, so losses are expected under load; this makes
them visible instead of assuming none. For lost event batches it also prints
when each run of consecutive losses started, relative to the run start and to
contact, since data after contact is cut from every replay. Exits 0 either
way: losses are a measurement, not an error.

Usage: python -m sim.check_lost sim/recordings/*/
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

from sim.recording import EVENT_TOPIC, NS_PER_S, PERIOD_NS, contact_time_ns, gaps, load_run, lost_runs
from sim.x3_size import X3_FOOTPRINT_RADIUS_M


def main(argv: list[str] | None = None) -> int:
    paths = sorted(Path(p) for p in (argv if argv is not None else sys.argv[1:]))
    if not paths:
        print("usage: python -m sim.check_lost RECORDING_DIR...", file=sys.stderr)
        return 2
    totals = {topic: [0, 0, 0] for topic in PERIOD_NS}
    longest_run, lost_before_contact = 0, 0
    for path in paths:
        rec, s, _ = load_run(path)
        for topic, g in gaps(rec).items():
            t = totals[topic]
            t[0] += g.expected
            t[1] += g.missing
            t[2] += g.duplicate_or_reordered
            flag = "LOST" if g.missing or g.duplicate_or_reordered else "ok"
            print(f"{path.name:36s} {topic:32s} expected {g.expected:6d} missing {g.missing:4d} "
                  f"reordered {g.duplicate_or_reordered:3d} largest gap {g.largest_gap_ns / 1e6:4.0f} ms  {flag}")
        start, end = rec.run_window_ns
        period = PERIOD_NS[EVENT_TOPIC]
        grid = np.arange((start // period + 1) * period, end + 1, period, dtype=np.int64)
        lost = np.setdiff1d(grid, rec.batch_t_ns)
        if lost.size:
            contact = contact_time_ns(rec, s, X3_FOOTPRINT_RADIUS_M)
            for first, length in lost_runs(lost, period):
                after = "no contact" if contact is None else f"{(first - contact) / 1e6:+.0f} ms from contact"
                print(f"    lost batches: {length} in a row from t={(first - start) / NS_PER_S:.3f} s ({after})")
                longest_run = max(longest_run, length)
            lost_before_contact += int(np.count_nonzero(lost < (contact if contact is not None else end + 1)))
    print()
    for topic, (expected, missing, reordered) in totals.items():
        print(f"total {topic:32s} expected {expected:8d} missing {missing:5d} ({100 * missing / expected:.4f} %) reordered {reordered}")
    print(f"longest run of lost event batches: {longest_run} ({longest_run * PERIOD_NS[EVENT_TOPIC] / 1e6:.0f} ms)")
    print(f"event batches lost before contact (inside the replayed windows): {lost_before_contact}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Event rates per camera batch over a set of recordings: mean, p99 and peak.

Rates are taken from the sensor stream (plugin events plus seeded background
noise), from the run start until the run ends or the X3 touches an obstacle.
Batches whose message was lost are left out rather than counted as empty.

Usage: python -m sim.event_rates sim/recordings/*/
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

from sim.recording import batch_counts, load_run, rate_summary
from sim.world_builder import CAMERA_RATE_HZ

COUNTER_MAX = 2**32 - 1


def run_rates(path: Path) -> tuple[str, str, np.ndarray, int]:
    """Scenario, scene, events per second of each received batch, and lost batches."""
    _, s, stream = load_run(path)
    counts = batch_counts(stream)
    lost = np.isin(stream.heartbeat_t_us, stream.lost_batch_t_us)
    return s.id, s.scene, counts[~lost] * float(CAMERA_RATE_HZ), int(lost.sum())


def _fmt(summary: dict[str, float]) -> str:
    return f"{summary['batches']:7d} {summary['mean'] / 1e6:8.3f} {summary['p99'] / 1e6:8.3f} {summary['peak'] / 1e6:8.3f}"


def main(argv: list[str] | None = None) -> int:
    paths = sorted(Path(p) for p in (argv if argv is not None else sys.argv[1:]))
    if not paths:
        print("usage: python -m sim.event_rates RECORDING_DIR...", file=sys.stderr)
        return 2
    print(f"rates in million events per second, per {1000 / CAMERA_RATE_HZ:g} ms batch")
    print(f"{'recording':36s} {'scene':5s} {'batches':>7s} {'mean':>8s} {'p99':>8s} {'peak':>8s} {'lost':>5s}")
    pooled, per_scene, results = [], {}, []
    for path in paths:
        scenario, scene, rates, lost = run_rates(path)
        summary = rate_summary(rates)
        results.append((path.name, summary))
        pooled.append(rates)
        per_scene.setdefault(scene, []).append(rates)
        print(f"{path.name:36s} {scene:5s} {_fmt(summary)} {lost:5d}")
    print()
    for scene in sorted(per_scene):
        print(f"{'all ' + scene:36s} {'':5s} {_fmt(rate_summary(np.concatenate(per_scene[scene])))}")
    total = rate_summary(np.concatenate(pooled))
    print(f"{'all recordings':36s} {'':5s} {_fmt(total)}")
    worst_name, worst = max(results, key=lambda r: r[1]["p99"])
    print()
    print(f"highest per-recording p99: {worst['p99'] / 1e6:.3f} M events/s ({worst_name})")
    print(f"highest peak: {max(r[1]['peak'] for r in results) / 1e6:.3f} M events/s")
    for label, rate in (("pooled mean", total["mean"]), ("highest p99", worst["p99"])):
        print(f"a 32-bit counter saturates after {COUNTER_MAX / rate:.0f} s at the {label} rate")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

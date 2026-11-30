"""Print manifest rows for recordings and videos kept outside git.

Sim s includes the settle time before the run; Wall s is how long recording took.

Usage: python -m sim.manifest sim/recordings/*/ build/videos/*.mp4
Recording rows hash the bag's MCAP file; video rows name the recording they show.
"""

from __future__ import annotations

import hashlib
import json
import sys
from pathlib import Path

from sim.flight_driver import SETTLE_S


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def main(argv: list[str] | None = None) -> int:
    paths = [Path(p) for p in (argv if argv is not None else sys.argv[1:])]
    print("| File | SHA-256 | Scenario config | Seed | Plugin commit | Recorded at | Sim s | Wall s |")
    print("|---|---|---|---|---|---|---|---|")
    for path in paths:
        if path.is_dir():
            meta = json.loads((path / "meta.json").read_text())
            (mcap,) = (path / "bag").glob("*.mcap")
            sim_s = (meta["run_end_ns"] - meta["run_start_ns"]) / 1e9 + SETTLE_S
            print(f"| `{path.name}/bag/{mcap.name}` | `{sha256(mcap)}` | `{meta['config']}` | {meta['seed']} "
                  f"| `{meta['plugin_commit'][:7]}` | `{meta['repo_commit'][:7]}` | {sim_s:.1f} | {meta['wall_s']} |")
        else:
            print(f"| `{path.name}` | `{sha256(path)}` | video of `{path.stem}` | | | | | |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

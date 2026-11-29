"""Check that replaying a recording gives identical data every time.

Loads each recording several times, each in a fresh Python process, and
compares the SHA-256 digests of the raw arrays and of the sensor stream
(which includes the seeded noise). Exits 1 if any replay differs.

Usage: python -m sim.check_replay [--repeats N] sim/recordings/*/
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path


def digests(path: Path) -> str:
    out = subprocess.run(
        [sys.executable, "-m", "sim.recording", str(path)], check=True, capture_output=True, text=True
    ).stdout
    return out.splitlines()[0]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--repeats", type=int, default=3)
    parser.add_argument("recordings", type=Path, nargs="+")
    args = parser.parse_args(argv)
    if args.repeats < 2:
        print("FAIL need at least two replays to compare", file=sys.stderr)
        return 2
    failures = 0
    for path in sorted(args.recordings):
        lines = {digests(path) for _ in range(args.repeats)}
        same = len(lines) == 1
        failures += not same
        print(f"{'SAME' if same else 'DIFFERENT'} x{args.repeats} {next(iter(lines)) if same else sorted(lines)}")
    print(f"{len(args.recordings) - failures} of {len(args.recordings)} recordings replay identically")
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())

"""Per closed-loop S1 run: the first ungated alarm row and the highest ungated count before it.

Reads only run.npz (the RTL's own count and gate). Rows before 1.6 s are left
out (takeoff). Usage: python3 results/phase-5/r1/early_peaks.py RUN_DIR...
"""

import sys
from pathlib import Path

import numpy as np

ROW_S = 0.002
TAKEOFF_S = 1.6
THRESHOLD = 40

for d in map(Path, sys.argv[1:]):
    r = np.load(d / "run.npz")
    count, gate = r["count"], r["gate"].astype(bool)
    t = np.arange(count.size) * ROW_S
    open_rows = ~gate & (t > TAKEOFF_S)
    alarms = np.flatnonzero(open_rows & (count >= THRESHOLD))
    stop = alarms[0] if alarms.size else count.size
    before = np.flatnonzero(open_rows[:stop])
    first = f"{t[alarms[0]]:.3f}" if alarms.size else "none"
    peak = f"{int(count[before].max())} at {t[before[np.argmax(count[before])]]:.3f} s" if before.size else "-"
    print(f"{d.name:28s} first alarm row {first:>6s} s; highest count before it {peak}")

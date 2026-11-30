"""Render a recording as a video: camera frames with the replayed events on top.

Usage (after `source scripts/sim_env.sh`):
    python -m sim.event_viewer sim/recordings/s1_pole30_v30_wrap_1131 --out build/s1.mp4

ON events are green, OFF events magenta. Each video frame shows the events of
one window ending at that frame's time, over the newest rendered camera frame.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np

from sim.recording import NS_PER_S, load, sensor_stream, to_t_us, unwrap_t_us
from sim.scenario_config import load as load_scenario

REPO_ROOT = Path(__file__).resolve().parents[1]
ON_BGR = (0, 255, 0)
OFF_BGR = (255, 0, 255)
BACKGROUND_GAIN = 0.6
BANNER_PX = 28


def _open_writer(path: Path, fps: float, size: tuple[int, int]):
    import cv2

    for codec in ("avc1", "mp4v"):
        writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*codec), fps, size)
        if writer.isOpened():
            return writer, codec
    raise RuntimeError(f"no usable video codec for {path}")


def render(recording: Path, out: Path, window_ms: float, fps: float, scale: int) -> str:
    """Write the video and return the codec used."""
    import cv2

    rec = load(recording, frames=True)
    scenario = load_scenario(REPO_ROOT / rec.meta["config"])
    stream = sensor_stream(rec, scenario)
    start_ns, end_ns = rec.run_window_ns
    window_ns = int(window_ms * 1e6)
    ev_t = unwrap_t_us(stream.events["t_us"])
    t0_us = int(to_t_us(np.array([start_ns]), start_ns, scenario.t_offset_us)[0])

    side = rec.frames.shape[1] * scale
    writer, codec = _open_writer(out, fps, (side, side + BANNER_PX))
    speed = (window_ns / NS_PER_S) * fps
    try:
        for t_ns in range(start_ns + window_ns, end_ns + 1, window_ns):
            hi_us = t0_us + (t_ns - start_ns) // 1000
            lo_us = hi_us - window_ns // 1000
            a, b = np.searchsorted(ev_t, [lo_us, hi_us], side="right")
            ev = stream.events[a:b]
            f = max(0, int(np.searchsorted(rec.frame_t_ns, t_ns, side="right")) - 1)
            gray = (rec.frames[f].astype(np.float32) * BACKGROUND_GAIN).astype(np.uint8)
            image = np.dstack([gray, gray, gray])
            on = ev["pol"] == 1
            image[ev["y"][on], ev["x"][on]] = ON_BGR
            image[ev["y"][~on], ev["x"][~on]] = OFF_BGR
            image = cv2.resize(image, (side, side), interpolation=cv2.INTER_NEAREST)
            banner = np.zeros((BANNER_PX, side, 3), np.uint8)
            text = f"{rec.meta['scenario']} seed {rec.meta['seed']}  t={(t_ns - start_ns) / NS_PER_S:5.2f}s  {ev.size:6d} ev/{window_ms:g}ms  {speed:g}x"
            cv2.putText(banner, text, (6, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1, cv2.LINE_AA)
            writer.write(np.vstack([banner, image]))
    finally:
        writer.release()
    return codec


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("recording", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--window-ms", type=float, default=10.0)
    parser.add_argument("--fps", type=float, default=50.0)
    parser.add_argument("--scale", type=int, default=4)
    args = parser.parse_args(argv)
    if args.window_ms <= 0 or args.fps <= 0 or args.scale < 1:
        print("FAIL window, fps and scale must be positive", file=sys.stderr)
        return 2
    codec = render(args.recording, args.out, args.window_ms, args.fps, args.scale)
    print(f"wrote {args.out} ({codec})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

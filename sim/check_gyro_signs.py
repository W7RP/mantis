"""Check the body-to-optical gyro mapping against how the image actually moves.

For a pure camera rotation w (optical frame), the image centre moves by
dx = -f * wy * dt and dy = +f * wx * dt pixels. This measures the frame-to-frame
shift with phase correlation and fits it against those predictions. A slope
near +1 means the axis and sign are right; near -1 means the sign is flipped.

Usage: python -m sim.check_gyro_signs YAW_RECORDING PITCH_RECORDING
The yaw recording should rotate in place (CAL); for pitch, the first moments
of an S1 run, when the drone tips forward before it has much speed.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path

import numpy as np

from sim.frames import body_flu_to_optical
from sim.recording import NS_PER_S, Recording, load
from sim.world_builder import CAMERA_HFOV_RAD, CAMERA_SIZE_PX

FOCAL_PX = (CAMERA_SIZE_PX / 2) / math.tan(CAMERA_HFOV_RAD / 2)
MIN_SHIFT_PX = 0.2
# Frames compared are this many camera periods apart, so shifts are large enough to measure.
FRAME_STEP = 10
PITCH_WINDOW_S = 0.6


def _mean_rate(rec: Recording, t0: int, t1: int) -> np.ndarray:
    sel = (rec.gyro_t_ns > t0) & (rec.gyro_t_ns <= t1)
    return body_flu_to_optical(rec.gyro_body_flu_radps[sel]).mean(axis=0)


def shifts(rec: Recording, t_start_ns: int, t_end_ns: int) -> tuple[np.ndarray, np.ndarray]:
    """Measured (dx, dy) and predicted (dx, dy) in pixels for frame pairs FRAME_STEP apart."""
    import cv2

    window = cv2.createHanningWindow((CAMERA_SIZE_PX, CAMERA_SIZE_PX), cv2.CV_32F)
    sel = np.flatnonzero((rec.frame_t_ns >= t_start_ns) & (rec.frame_t_ns <= t_end_ns))
    measured, predicted = [], []
    for i, j in zip(sel[:-FRAME_STEP], sel[FRAME_STEP:]):
        (dx, dy), _ = cv2.phaseCorrelate(rec.frames[i].astype(np.float32), rec.frames[j].astype(np.float32), window)
        w = _mean_rate(rec, int(rec.frame_t_ns[i]), int(rec.frame_t_ns[j]))
        dt = (rec.frame_t_ns[j] - rec.frame_t_ns[i]) / NS_PER_S
        measured.append((dx, dy))
        predicted.append((-FOCAL_PX * w[1] * dt, FOCAL_PX * w[0] * dt))
    return np.asarray(measured), np.asarray(predicted)


def fit(measured: np.ndarray, predicted: np.ndarray) -> tuple[float, float, int]:
    """Least-squares slope through the origin, correlation, and samples used."""
    use = np.abs(predicted) >= MIN_SHIFT_PX
    m, p = measured[use], predicted[use]
    if p.size < 3:
        return math.nan, math.nan, int(p.size)
    return float(np.dot(m, p) / np.dot(p, p)), float(np.corrcoef(m, p)[0, 1]), int(p.size)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("yaw_recording", type=Path)
    parser.add_argument("pitch_recording", type=Path)
    args = parser.parse_args(argv)

    print(f"focal length {FOCAL_PX:.2f} px; pairs with predicted shift under {MIN_SHIFT_PX} px are skipped")
    yaw = load(args.yaw_recording, frames=True)
    m, p = shifts(yaw, *yaw.run_window_ns)
    slope, corr, n = fit(m[:, 0], p[:, 0])
    print(f"yaw   ({args.yaw_recording.name}): dx vs -f*wy*dt  slope {slope:+.3f}  r {corr:+.3f}  pairs {n}")

    pitch = load(args.pitch_recording, frames=True)
    start, _ = pitch.run_window_ns
    m, p = shifts(pitch, start, start + int(PITCH_WINDOW_S * NS_PER_S))
    slope_p, corr_p, n_p = fit(m[:, 1], p[:, 1])
    print(f"pitch ({args.pitch_recording.name}, first {PITCH_WINDOW_S} s): dy vs +f*wx*dt  slope {slope_p:+.3f}  r {corr_p:+.3f}  pairs {n_p}")

    det = float(np.linalg.det(np.array([[0, -1, 0], [0, 0, -1], [1, 0, 0]])))
    print(f"mapping determinant {det:+.0f}: a proper rotation, so wz follows once wx and wy are right")
    ok = slope > 0.5 and corr > 0.5 and slope_p > 0.5 and corr_p > 0.5
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

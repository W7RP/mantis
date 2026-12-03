"""Render the demo video of one captured closed-loop run (sim.closed_loop --capture).

Left: the chase camera behind the drone. Right: the event camera with the
last 10 ms of the plugin's events (ON green, OFF magenta). Bottom: the
command and FSM state from the bridge, the detector's corridor count, and a
timeline of events per 2 ms with the state as a colour band. Distance and
speed are ground truth, shown for the viewer only; nothing in the loop reads
them.

Usage: python -m sim.demo_video sim/runs/rtl/s1_pole30_v20_1101 --out build/videos/demo.mp4
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

from sim.scenario_config import load
from sim.score_closed_loop import nearest_surface_m
from sim.x3_size import X3_FOOTPRINT_RADIUS_M

REPO_ROOT = Path(__file__).resolve().parents[1]
NS_PER_S = 1_000_000_000
FPS = 25
EVENT_WINDOW_NS = 10_000_000
CHASE_W, CHASE_H = 640, 360
EV_SIDE = 360
STRIP_H = 150
WIDTH = CHASE_W + EV_SIDE
ON_BGR = (0, 255, 0)
OFF_BGR = (255, 0, 255)
STATE_BGR = {"START": (160, 160, 160), "CRUISE": (80, 200, 80), "BRAKE": (40, 40, 230), "FAULT": (0, 160, 255)}
SPEED_WINDOW_STEPS = 10
TOP_X, TOP_Y, TOP_W, TOP_H = 330, 26, 300, 80


def fsm_states(run: dict) -> list[str]:
    """START until the first CRUISE; FAULT once a timeout is set; else the command."""
    out, cruised = [], False
    for act, cam, gyro in zip(run["action"], run["cam_timeout"], run["gyro_timeout"]):
        cruised |= act == 0
        if cam or gyro:
            out.append("FAULT")
        elif act == 0:
            out.append("CRUISE")
        else:
            out.append("BRAKE" if cruised else "START")
    return out


def _top_view(canvas: np.ndarray, s, xs: np.ndarray, ys: np.ndarray) -> None:
    """Ground-truth map seen from above, for the viewer: path so far, the X3
    footprint now, and the obstacles. The chase camera alone hides the gap."""
    import cv2

    x0, y0, w, h = TOP_X, TOP_Y, TOP_W, TOP_H
    x_lo = -1.0
    x_hi = max([o.x_m for o in s.obstacles], default=20.0) + 2.0
    scale = w / (x_hi - x_lo)
    cv2.rectangle(canvas, (x0, y0), (x0 + w, y0 + h), (30, 30, 30), -1)

    def px(x: float, y: float) -> tuple[int, int]:
        return int(x0 + (x - x_lo) * scale), int(y0 + h / 2 - y * scale)

    for o in s.obstacles:
        cv2.circle(canvas, px(o.x_m, o.y_m), max(2, int(o.half_width_m * scale)), (255, 255, 255), -1)
    pts = np.array([px(x, y) for x, y in zip(xs[::20], ys[::20])], np.int32)
    if len(pts) > 1:
        cv2.polylines(canvas, [pts.reshape(-1, 1, 2)], False, (0, 200, 255), 1, cv2.LINE_AA)
    cv2.circle(canvas, px(xs[-1], ys[-1]), max(2, int(X3_FOOTPRINT_RADIUS_M * scale)), (0, 140, 255), 1, cv2.LINE_AA)
    cv2.putText(canvas, "top view, ground truth", (x0 + 4, y0 + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.38,
                (220, 220, 220), 1, cv2.LINE_AA)


def _writer(path: Path, size: tuple[int, int]):
    import cv2

    for codec in ("avc1", "mp4v"):
        w = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*codec), FPS, size)
        if w.isOpened():
            return w, codec
    raise RuntimeError(f"no usable video codec for {path}")


def render(run_dir: Path, out: Path) -> tuple[str, int]:
    import cv2

    meta = json.loads((run_dir / "meta.json").read_text())
    s = load(REPO_ROOT / meta["config"])
    run = dict(np.load(run_dir / "run.npz"))
    cap = np.load(run_dir / "capture.npz")
    start = meta["run_start_ns"]
    t_steps = run["t_ns"]
    states = fsm_states(run)
    n = SPEED_WINDOW_STEPS
    speed = np.zeros(t_steps.size)
    dt = (t_steps[n:] - t_steps[:-n]) / NS_PER_S
    speed[n:] = np.hypot(run["x_m"][n:] - run["x_m"][:-n], run["y_m"][n:] - run["y_m"][:-n]) / dt
    clearance = nearest_surface_m(s, run["x_m"], run["y_m"]) - X3_FOOTPRINT_RADIUS_M
    ev = cap["events"]
    ev = ev[np.argsort(ev["t_ns"], kind="stable")]
    rate = np.convolve(run["plugin_events"].astype(float), np.ones(10) / 10, mode="same")
    rate_max = max(float(rate.max()), 1.0)

    writer, codec = _writer(out, (WIDTH, CHASE_H + STRIP_H))
    frames = 0
    try:
        for tau in range(int(t_steps[0]), int(t_steps[-1]) + 1, NS_PER_S // FPS):
            k = int(np.clip(np.searchsorted(t_steps, tau, side="right") - 1, 0, t_steps.size - 1))
            canvas = np.zeros((CHASE_H + STRIP_H, WIDTH, 3), np.uint8)

            ci = int(np.searchsorted(cap["chase_t_ns"], tau, side="right")) - 1
            if ci >= 0:
                canvas[:CHASE_H, :CHASE_W] = cv2.cvtColor(cap["chase"][ci], cv2.COLOR_RGB2BGR)[:CHASE_H, :CHASE_W]

            _top_view(canvas, s, run["x_m"][: k + 1], run["y_m"][: k + 1])

            fi = int(np.searchsorted(cap["camera_t_ns"], tau, side="right")) - 1
            gray = cap["camera"][max(fi, 0)][..., 0].astype(np.float32) * 0.5
            img = np.dstack([gray, gray, gray]).astype(np.uint8)
            a, b = np.searchsorted(ev["t_ns"], [tau - EVENT_WINDOW_NS, tau], side="right")
            w = ev[a:b]
            on = w["pol"] == 1
            img[w["y"][on], w["x"][on]] = ON_BGR
            img[w["y"][~on], w["x"][~on]] = OFF_BGR
            canvas[:EV_SIDE, CHASE_W:] = cv2.resize(img, (EV_SIDE, EV_SIDE), interpolation=cv2.INTER_NEAREST)
            cv2.putText(canvas, "event camera, last 10 ms", (CHASE_W + 8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (255, 255, 255), 1, cv2.LINE_AA)
            cv2.putText(canvas, "chase camera (view only)", (8, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                        (255, 255, 255), 1, cv2.LINE_AA)

            y0 = CHASE_H
            st = states[k]
            cv2.rectangle(canvas, (0, y0), (WIDTH, y0 + 34), STATE_BGR[st], -1)
            t_run = (tau - start) / NS_PER_S
            head = (f"{meta['scenario']} seed {meta['seed']}   t = {t_run:5.2f} s   FSM {st:6s}  command "
                    f"{'CRUISE' if run['action'][k] == 0 else 'BRAKE'}   corridor count {int(run['count'][k]):3d}"
                    f"   alarm {'yes' if run['alarm'][k] else 'no'}")
            cv2.putText(canvas, head, (8, y0 + 23), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 1, cv2.LINE_AA)
            truth = (f"ground truth, display only: speed {speed[k]:4.2f} m/s   clearance to pole "
                     f"{clearance[k]:5.2f} m   events this 2 ms {int(run['plugin_events'][k]):5d}")
            cv2.putText(canvas, truth, (8, y0 + 54), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (220, 220, 220), 1, cv2.LINE_AA)

            # Timeline: events per 2 ms (10-step mean) over the run, state band below, cursor at now.
            top, bot = y0 + 66, y0 + STRIP_H - 18
            xs = np.linspace(8, WIDTH - 8, t_steps.size).astype(int)
            ys = (bot - (rate / rate_max) * (bot - top)).astype(int)
            pts = np.stack([xs, ys], axis=1)
            cv2.polylines(canvas, [pts.reshape(-1, 1, 2)], False, (200, 200, 200), 1, cv2.LINE_AA)
            for i in range(0, t_steps.size, 4):
                cv2.line(canvas, (int(xs[i]), bot + 4), (int(xs[i]), bot + 12), STATE_BGR[states[i]], 2)
            cv2.line(canvas, (int(xs[k]), top), (int(xs[k]), bot + 12), (255, 255, 255), 1)
            cv2.putText(canvas, "events per 2 ms", (10, top + 12), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1,
                        cv2.LINE_AA)
            writer.write(canvas)
            frames += 1
    finally:
        writer.release()
    return codec, frames


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("run", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args(argv)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    codec, frames = render(args.run, args.out)
    print(f"wrote {args.out} ({codec}, {frames} frames at {FPS} fps, {frames / FPS:.1f} s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())

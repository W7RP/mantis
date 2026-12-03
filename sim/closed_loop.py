"""Fly one scenario in closed loop: Gazebo, the lockstep bridge and the verilated mantis_top.

Usage (after `source scripts/sim_env.sh`):
    python -m sim.closed_loop sim/scenarios/dev/s1_pole30_v20.toml --seed 1101
    python -m sim.closed_loop CONFIG --seed N --detector baseline --slot 3

Every 2 ms: send the flight adapter's setpoint for the current command, step
Gazebo by one camera period, then ask the bridge to run mantis_top up to the
new time and return the next command (docs/ARCHITECTURE.md, lockstep).
Writes sim/runs/<detector>/<id>_<seed>/ with run.npz (one row per step: the
bridge's answer and, for scoring only, the ground-truth pose), meta.json and
the logs. --capture also keeps the camera images, the chase camera and the
plugin's events for the demo video.
"""

from __future__ import annotations

import argparse
import fcntl
import hashlib
import json
import os
import subprocess
import sys
import time
from dataclasses import asdict
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

from model.fixed_model import FixedConfig
from model.params import BASELINE, FRONT_END, TTC
from sim.flight_driver import SETTLE_S, brake_command, command
from sim.lockstep import NS_PER_S, STEP_NS, Plant, isolate
from sim.record import _git, _gz_version, _start, _stop
from sim.recording import decode_event_array
from sim.scenario_config import ConfigError, check, load
from sim.world_builder import EVENT_TOPIC, build_world, start_position, write_textures

REPO_ROOT = Path(__file__).resolve().parents[1]
PLUGIN_DIR = REPO_ROOT / "sim" / "third_party" / "gz_event_camera_plugin"
DEFAULT_OUT = REPO_ROOT / "sim" / "runs"
BRIDGE_SERVICE = "/mantis_bridge/step"
STEP_TIMEOUT_S = 30.0
ACT_CRUISE, ACT_BRAKE = 0, 1

FIELDS = (
    "action", "rtl_action", "cmd_changed", "cmd_latency_cycles", "cam_timeout", "gyro_timeout",
    "decision_seen", "alarm", "side", "gate", "count", "baseline_alarm", "accepted", "filtered",
    "dropped", "alarms", "ticks", "plugin_events", "noise_events", "gyro_samples", "heartbeat",
    "batch_lost", "cycle",
)


def rtl_config() -> FixedConfig:
    return FixedConfig.from_float(FRONT_END, TTC)


def _bridge_cmd(s, seed: int, detector: str, cam_stop_ns: int, gyro_stop_ns: int) -> list[str]:
    params = {
        "seed": seed,
        "noise_rate_hz_per_px": float(s.noise_rate_hz_per_px),
        "t_offset_us": s.t_offset_us,
        "cam_stop_ns": cam_stop_ns,
        "gyro_stop_ns": gyro_stop_ns,
        "detector": detector,
        "baseline_window_ticks": BASELINE.window_ticks,
        "baseline_rate_evps": float(BASELINE.rate_threshold_evps),
        "cfg.ego_comp_en": 0,
    }
    params.update({f"cfg.{k}": v for k, v in asdict(rtl_config()).items()})
    args = ["ros2", "run", "mantis_bridge", "bridge_node", "--ros-args"]
    for k, v in params.items():
        args += ["-p", f"{k}:={v}"]
    return args


class Runner:
    """The ROS side of the runner: the bridge's step service, and the plugin's events when capturing."""

    def __init__(self, capture: bool) -> None:
        import rclpy
        from mantis_bridge.srv import Step
        from rclpy.qos import qos_profile_sensor_data

        rclpy.init()
        self._rclpy = rclpy
        self._step_type = Step
        self.node = rclpy.create_node("mantis_runner")
        self.client = self.node.create_client(Step, BRIDGE_SERVICE)
        self.events_t: list[int] = []
        self.events: list[np.ndarray] = []
        if capture:
            from event_camera_plugin.msg import EventArray

            self.node.create_subscription(EventArray, EVENT_TOPIC, self._on_events, qos_profile_sensor_data, raw=True)

    def _on_events(self, data: bytes) -> None:
        stamp, ev = decode_event_array(data)
        self.events_t.append(stamp)
        self.events.append(ev)

    def wait_for_bridge(self, timeout_s: float = 60.0) -> None:
        if not self.client.wait_for_service(timeout_sec=timeout_s):
            raise TimeoutError("the bridge's step service did not appear")

    def step(self, t_ns: int, reset: bool = False):
        req = self._step_type.Request()
        req.t_ns = t_ns
        req.reset = reset
        future = self.client.call_async(req)
        self._rclpy.spin_until_future_complete(self.node, future, timeout_sec=STEP_TIMEOUT_S)
        res = future.result()
        if res is None:
            raise TimeoutError(f"bridge step {t_ns} timed out")
        if not res.ok:
            raise RuntimeError(f"bridge step {t_ns} failed: {res.error}")
        return res

    def close(self) -> None:
        self.node.destroy_node()
        self._rclpy.shutdown()


def fly(config: Path, seed: int, detector: str, out_root: Path, capture: bool, hold_s: float = 0.0) -> Path:
    if "held-out" in config.resolve().parts:
        raise ConfigError("held-out scenarios are not run before Phase 8")
    s = load(config)
    errors = check(s)
    if errors:
        raise ConfigError(f"{config}: " + "; ".join(errors))
    if seed not in s.seeds:
        raise ConfigError(f"seed {seed} is not in {config}")

    out = out_root / detector / f"{s.id}_{seed}"
    if out.exists():
        raise FileExistsError(f"{out} exists; remove it to fly again")
    out.mkdir(parents=True)
    world = out / "world.sdf"
    world.write_text(build_world(s, seed, write_textures(REPO_ROOT / "build" / "textures"), chase_camera=capture))
    start_xy = start_position(s, seed)

    run_start = round(SETTLE_S * NS_PER_S)
    scenario_end = run_start + round(s.duration_s * NS_PER_S / STEP_NS) * STEP_NS
    # The hold keeps flying in closed loop after the scenario ends, only to
    # see whether a stopped drone stays stopped; scoring judges R1, R2 and R9
    # on the scenario's own duration.
    run_end = scenario_end + round(hold_s * NS_PER_S / STEP_NS) * STEP_NS
    cam_stop = gyro_stop = -1
    if s.fault is not None:
        at = run_start + round(s.fault.at_s * NS_PER_S / STEP_NS) * STEP_NS
        cam_stop = at if s.fault.source in ("camera", "both") else -1
        gyro_stop = at if s.fault.source in ("gyro", "both") else -1

    rows: dict[str, list] = {k: [] for k in ("t_ns", "x_m", "y_m", "z_m", "yaw_rad", *FIELDS)}
    # Read before flying: the code that flies is the code at the start.
    repo_commit = _git("rev-parse", "HEAD")
    repo_dirty = bool(_git("status", "--porcelain", "--untracked-files=no"))
    wall_start = time.monotonic()
    plant = Plant(world, out, capture=capture)
    bridge = _start(_bridge_cmd(s, seed, detector, cam_stop, gyro_stop), out / "bridge.log")
    runner = Runner(capture)
    try:
        plant.wait_ready()
        runner.wait_for_bridge()
        action = ACT_BRAKE
        state = plant.step()
        while plant.t_ns < run_end:
            if plant.t_ns < run_start:
                c = command(s, state, start_xy, None)
            elif action == ACT_CRUISE:
                c = command(s, state, start_xy, (plant.t_ns - run_start) / NS_PER_S)
            else:
                c = brake_command(state)
            plant.send(c)
            state = plant.step()
            if plant.t_ns < run_start:
                continue
            if plant.t_ns == run_start:
                runner.step(plant.t_ns, reset=True)
                continue
            res = runner.step(plant.t_ns)
            action = res.action
            for k, v in (("t_ns", state.t_ns), ("x_m", state.x_m), ("y_m", state.y_m), ("z_m", state.z_m),
                         ("yaw_rad", state.yaw_rad)):
                rows[k].append(v)
            for k in FIELDS:
                rows[k].append(getattr(res, k))
            if bridge.poll() is not None:
                raise RuntimeError("the bridge exited; see bridge.log")
    finally:
        runner.close()
        _stop(bridge, "bridge")
        plant.close()
    wall_s = time.monotonic() - wall_start

    np.savez_compressed(out / "run.npz", **{k: np.asarray(v) for k, v in rows.items()})
    if capture:
        np.savez_compressed(
            out / "capture.npz",
            camera_t_ns=np.asarray(plant.camera.t_ns), camera=np.stack(plant.camera.images),
            chase_t_ns=np.asarray(plant.chase.t_ns), chase=np.stack(plant.chase.images),
            events=np.concatenate(runner.events) if runner.events else np.empty(0),
        )
    meta = {
        "scenario": s.id,
        "config": str(config.resolve().relative_to(REPO_ROOT)),
        "config_sha256": hashlib.sha256(config.read_bytes()).hexdigest(),
        "seed": seed,
        "detector": detector,
        "run_start_ns": run_start,
        "scenario_end_ns": scenario_end,
        "run_end_ns": run_end,
        "hold_s": hold_s,
        "cam_stop_ns": cam_stop,
        "gyro_stop_ns": gyro_stop,
        "start_xy_m": list(start_xy),
        "cfg": asdict(rtl_config()),
        "baseline": asdict(BASELINE),
        "wall_s": round(wall_s, 1),
        "step_retries": plant.retries,
        "repo_commit": repo_commit,
        "repo_dirty": repo_dirty,
        "plugin_commit": _git("rev-parse", "HEAD", cwd=PLUGIN_DIR),
        "gz_sim": _gz_version(),
        "renderer": "d3d12" if os.environ.get("GALLIUM_DRIVER") == "d3d12" else "llvmpipe",
        "flown_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }
    (out / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("config", type=Path)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--detector", choices=("rtl", "baseline"), default="rtl")
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    parser.add_argument("--slot", type=int, default=0, help="isolation slot, one per parallel run")
    parser.add_argument("--capture", action="store_true", help="keep images and events for the demo video")
    parser.add_argument("--hold-s", type=float, default=0.0,
                        help="keep flying this long after the scenario ends, to check that a stop holds")
    args = parser.parse_args(argv)
    if args.hold_s < 0:
        print("FAIL --hold-s must not be negative", file=sys.stderr)
        return 2
    isolate(args.slot)
    lock_path = REPO_ROOT / "build" / f"closed_loop_slot{args.slot}.lock"
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    with lock_path.open("w") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print(f"FAIL slot {args.slot} is in use", file=sys.stderr)
            return 1
        try:
            out = fly(args.config, args.seed, args.detector, args.out, args.capture, args.hold_s)
        except (ConfigError, FileExistsError, RuntimeError, TimeoutError, subprocess.CalledProcessError) as exc:
            print(f"FAIL {args.config} seed {args.seed}: {exc}", file=sys.stderr)
            return 1
    print(f"flew {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

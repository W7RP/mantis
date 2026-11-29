"""Record one scenario run to an MCAP bag: events, camera frames, IMU and ground truth.

Usage (after `source scripts/sim_env.sh`):
    python -m sim.record sim/scenarios/dev/s1_pole30_v20.toml --seed 1101

Writes sim/recordings/<id>_<seed>/ with bag/, world.sdf, meta.json and the logs.
Gazebo starts paused; the bag must have subscribed to every topic before the
world runs, so nothing before the run start is missed.
"""

from __future__ import annotations

import argparse
import fcntl
import hashlib
import json
import os
import signal
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

from sim.flight_driver import SETTLE_S, FlightDriver
from sim.scenario_config import ConfigError, check, load
from sim.world_builder import (
    CAMERA_TOPIC,
    EVENT_TOPIC,
    IMU_TOPIC,
    TRUTH_TOPIC,
    TWIST_TOPIC,
    WORLD_NAME,
    build_world,
    start_position,
    write_textures,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
PLUGIN_DIR = REPO_ROOT / "sim" / "third_party" / "gz_event_camera_plugin"
TEXTURE_DIR = REPO_ROOT / "build" / "textures"
DEFAULT_OUT = REPO_ROOT / "sim" / "recordings"
LOCK_FILE = REPO_ROOT / "build" / "record.lock"

BRIDGED = {
    CAMERA_TOPIC: ("sensor_msgs/msg/Image", "gz.msgs.Image"),
    IMU_TOPIC: ("sensor_msgs/msg/Imu", "gz.msgs.IMU"),
    TRUTH_TOPIC: ("nav_msgs/msg/Odometry", "gz.msgs.Odometry"),
}
RECORDED = [EVENT_TOPIC, *BRIDGED]
BRIDGE_QUEUE = 1000
STARTUP_TIMEOUT_S = 60.0
STOP_TIMEOUT_S = 30.0
# Wall-time allowance per simulated second; the run is aborted past this.
WALL_PER_SIM_S = 20.0


def _bridge_config(path: Path) -> None:
    lines = []
    for topic, (ros_type, gz_type) in BRIDGED.items():
        lines += [
            f'- ros_topic_name: "{topic}"',
            f'  gz_topic_name: "{topic}"',
            f'  ros_type_name: "{ros_type}"',
            f'  gz_type_name: "{gz_type}"',
            "  direction: GZ_TO_ROS",
            "  lazy: false",
            f"  publisher_queue: {BRIDGE_QUEUE}",
            f"  subscriber_queue: {BRIDGE_QUEUE}",
        ]
    path.write_text("\n".join(lines) + "\n")


def _start(cmd: list[str], log: Path) -> subprocess.Popen:
    # Own process group, so a stop reaches the children that ros2 run spawns.
    return subprocess.Popen(cmd, stdout=log.open("w"), stderr=subprocess.STDOUT, start_new_session=True)


def _stop(proc: subprocess.Popen, name: str) -> None:
    if proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(STOP_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        print(f"{name} ignored SIGINT; killing it", file=sys.stderr)
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()


def _wait_for_subscriptions(bag_log: Path, procs: dict[str, subprocess.Popen]) -> None:
    deadline = time.monotonic() + STARTUP_TIMEOUT_S
    while time.monotonic() < deadline:
        for name, proc in procs.items():
            if proc.poll() is not None:
                raise RuntimeError(f"{name} exited early; see its log")
        text = bag_log.read_text(errors="replace")
        if all(f"Subscribed to topic '{t}'" in text for t in RECORDED):
            return
        time.sleep(0.2)
    raise TimeoutError("the bag did not subscribe to every topic in time")


def _unpause() -> None:
    subprocess.run(
        [
            "gz", "service", "-s", f"/world/{WORLD_NAME}/control",
            "--reqtype", "gz.msgs.WorldControl", "--reptype", "gz.msgs.Boolean",
            "--timeout", "5000", "--req", "pause: false",
        ],
        check=True,
        capture_output=True,
    )


def _git(*args: str, cwd: Path = REPO_ROOT) -> str:
    return subprocess.run(["git", *args], cwd=cwd, check=True, capture_output=True, text=True).stdout.strip()


def _gz_version() -> str:
    return subprocess.run(["gz", "sim", "--versions"], check=True, capture_output=True, text=True).stdout.strip()


def record(config: Path, seed: int, out_root: Path) -> Path:
    if "held-out" in config.resolve().parts:
        raise ConfigError("held-out scenarios are not run before Phase 8")
    s = load(config)
    errors = check(s)
    if errors:
        raise ConfigError(f"{config}: " + "; ".join(errors))
    if seed not in s.seeds:
        raise ConfigError(f"seed {seed} is not in {config}")
    plugin_path = os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "").split(":")
    if not any(Path(p, "libEventCameraPlugin.so").exists() for p in plugin_path if p):
        raise RuntimeError("event plugin not on GZ_SIM_SYSTEM_PLUGIN_PATH; source scripts/sim_env.sh")

    out = out_root / f"{s.id}_{seed}"
    if out.exists():
        raise FileExistsError(f"{out} exists; remove it to record again")
    out.mkdir(parents=True)
    textures = write_textures(TEXTURE_DIR)
    world = out / "world.sdf"
    world.write_text(build_world(s, seed, textures))
    bridge_yaml = out / "bridge.yaml"
    _bridge_config(bridge_yaml)

    procs: dict[str, subprocess.Popen] = {}
    try:
        procs["gazebo"] = _start(["gz", "sim", "-s", "--headless-rendering", "-v", "2", str(world)], out / "gazebo.log")
        procs["bridge"] = _start(
            ["ros2", "run", "ros_gz_bridge", "parameter_bridge", "--ros-args", "-p", f"config_file:={bridge_yaml}"],
            out / "bridge.log",
        )
        procs["bag"] = _start(
            ["ros2", "bag", "record", "-s", "mcap", "-o", str(out / "bag"), "--topics", *RECORDED],
            out / "bag.log",
        )
        _wait_for_subscriptions(out / "bag.log", procs)
        driver = FlightDriver(s, start_position(s, seed), TRUTH_TOPIC, TWIST_TOPIC)
        wall_start = time.monotonic()
        _unpause()
        times = driver.wait((s.duration_s + SETTLE_S) * WALL_PER_SIM_S)
        wall_s = time.monotonic() - wall_start
    finally:
        for name in ("bag", "bridge", "gazebo"):
            if name in procs:
                _stop(procs[name], name)

    meta = {
        "scenario": s.id,
        "config": str(config.resolve().relative_to(REPO_ROOT)),
        "config_sha256": hashlib.sha256(config.read_bytes()).hexdigest(),
        "seed": seed,
        "run_start_ns": times.run_start_ns,
        "run_end_ns": times.run_end_ns,
        "start_xy_m": list(start_position(s, seed)),
        "wall_s": round(wall_s, 1),
        "repo_commit": _git("rev-parse", "HEAD"),
        "repo_dirty": bool(_git("status", "--porcelain", "--untracked-files=no")),
        "plugin_commit": _git("rev-parse", "HEAD", cwd=PLUGIN_DIR),
        "gz_sim": _gz_version(),
        "renderer": "d3d12" if os.environ.get("GALLIUM_DRIVER") == "d3d12" else "llvmpipe",
        "recorded_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
    }
    (out / "meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    return out


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("config", type=Path)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args(argv)
    LOCK_FILE.parent.mkdir(parents=True, exist_ok=True)
    with LOCK_FILE.open("w") as lock:
        try:
            # Two runs at once would share Gazebo and ROS topics and mix their data.
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print("FAIL another recording is running", file=sys.stderr)
            return 1
        return _record_and_report(args)


def _record_and_report(args: argparse.Namespace) -> int:
    try:
        out = record(args.config, args.seed, args.out)
    except (ConfigError, FileExistsError, RuntimeError, TimeoutError, subprocess.CalledProcessError) as exc:
        print(f"FAIL {exc}", file=sys.stderr)
        return 1
    print(f"recorded {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

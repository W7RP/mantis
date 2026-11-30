"""Measure which yaw motions the X3 can fly in hover while holding 1.5 m.

Runs Gazebo on the calibration world, commands steady yaw rates and yaw sines
(feed-forward rate plus heading feedback, as sim.flight_driver does), and
prints achieved rate or swing and the altitude range for each.

Usage (after `source scripts/sim_env.sh`): python -m sim.x3_yaw_limits
"""

from __future__ import annotations

import math
import os
import signal
import subprocess
import threading
import time
from pathlib import Path

from sim.flight_driver import ALTITUDE_GAIN_PER_S, YAW_GAIN_PER_S, yaw_from_quaternion
from sim.scenario_config import ALTITUDE_M, load
from sim.world_builder import TRUTH_TOPIC, TWIST_TOPIC, build_world, write_textures

REPO_ROOT = Path(__file__).resolve().parents[1]
CONFIG = REPO_ROOT / "sim" / "scenarios" / "calib" / "cal_yaw_sine.toml"
WORK = REPO_ROOT / "build" / "x3_yaw_limits"
STEADY_RATES_RPS = (0.4, 0.6, 0.9, 1.2)
SINES = ((0.35, 0.25), (0.3, 0.3), (0.35, 0.5), (0.3, 0.8), (0.2, 1.0))
TEST_S = 6.0
REST_S = 3.0
CONTROL_PERIOD_S = 0.01


class Probe:
    def __init__(self) -> None:
        from gz.msgs10.odometry_pb2 import Odometry
        from gz.msgs10.twist_pb2 import Twist
        from gz.transport13 import Node

        self._twist = Twist
        self._lock = threading.Lock()
        self._state: dict[str, float] = {}
        self._node = Node()
        self._pub = self._node.advertise(TWIST_TOPIC, Twist)
        self._node.subscribe(Odometry, TRUTH_TOPIC, self._on_odom)

    def _on_odom(self, m) -> None:
        q = m.pose.orientation
        with self._lock:
            self._state = {
                "t": m.header.stamp.sec + m.header.stamp.nsec * 1e-9,
                "z": m.pose.position.z,
                "yaw": yaw_from_quaternion(q.w, q.x, q.y, q.z),
                "wz": m.twist.angular.z,
            }

    def state(self) -> dict[str, float]:
        with self._lock:
            return dict(self._state)

    def fly(self, yaw_rate_of, duration_s: float) -> list[dict[str, float]]:
        """Hold altitude and command yaw_rate_of(t, yaw) for duration_s of sim time."""
        while not self.state():
            time.sleep(0.05)
        t0 = self.state()["t"]
        log = []
        while (s := self.state())["t"] - t0 < duration_s:
            m = self._twist()
            m.linear.z = ALTITUDE_GAIN_PER_S * (ALTITUDE_M - s["z"])
            m.angular.z = yaw_rate_of(s["t"] - t0, s["yaw"])
            self._pub.publish(m)
            log.append({**s, "t": s["t"] - t0})
            time.sleep(CONTROL_PERIOD_S)
        return log


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def main() -> int:
    WORK.mkdir(parents=True, exist_ok=True)
    s = load(CONFIG)
    world = WORK / "world.sdf"
    world.write_text(build_world(s, s.seeds[0], write_textures(REPO_ROOT / "build" / "textures")))
    print("each case runs in a fresh Gazebo after a 3 s hover; the control loop runs on wall time, so repeats vary a little")
    print("steady yaw rate (second half of each test)")
    for rate in STEADY_RATES_RPS:
        log = _case(world, lambda t, yaw, y0, r=rate: r)
        late = log[len(log) // 2 :]
        mean = sum(x["wz"] for x in late) / len(late)
        print(f"  command {rate:4.2f} rad/s: achieved {mean:5.2f} rad/s, z {_z_range(log)}")
    print(f"yaw sines, feed-forward plus heading gain {YAW_GAIN_PER_S}/s (swing after the first 2 s)")
    for amp, freq in SINES:
        w = 2 * math.pi * freq

        def rate_of(t: float, yaw: float, y0: float, a: float = amp, w: float = w) -> float:
            return a * w * math.cos(w * t) + YAW_GAIN_PER_S * _wrap(y0 + a * math.sin(w * t) - yaw)

        log = _case(world, rate_of)
        late = [_wrap(x["yaw"] - log[0]["yaw"]) for x in log if x["t"] > 2.0]
        swing = (max(late) - min(late)) / 2
        print(
            f"  {amp:.2f} rad at {freq:.2f} Hz (needs {amp * w:.2f} rad/s, {amp * w * w:.2f} rad/s^2): "
            f"swing {swing:.2f} rad ({100 * swing / amp:.0f} %), z {_z_range(log)}"
        )
    return 0


def _z_range(log: list[dict[str, float]]) -> str:
    return f"{min(x['z'] for x in log):.2f} to {max(x['z'] for x in log):.2f} m"


def _case(world: Path, yaw_rate_of) -> list[dict[str, float]]:
    """Hover in a fresh simulation, then fly yaw_rate_of(t, yaw, start_yaw) for TEST_S."""
    gz = subprocess.Popen(
        ["gz", "sim", "-s", "-r", "--headless-rendering", "-v", "1", str(world)],
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True,
    )
    try:
        probe = Probe()
        probe.fly(lambda t, yaw: 0.0, REST_S)
        y0 = probe.state()["yaw"]
        return probe.fly(lambda t, yaw: yaw_rate_of(t, yaw, y0), TEST_S)
    finally:
        os.killpg(gz.pid, signal.SIGINT)
        gz.wait()

if __name__ == "__main__":
    raise SystemExit(main())

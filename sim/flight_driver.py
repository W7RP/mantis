"""Fly a scenario's cruise profile on the X3 through Gazebo's velocity controller.

This is the CRUISE part of the flight adapter: it reads odometry (standing in
for an autopilot's own estimate, decision 17) and sends body-frame velocity and
yaw rate. Nothing here reaches the detector.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass

from sim.scenario_config import ALTITUDE_M, Scenario

SETTLE_S = 2.0
COMMAND_PERIOD_S = 0.01
ALTITUDE_GAIN_PER_S = 2.0
LATERAL_GAIN_PER_S = 1.0
YAW_GAIN_PER_S = 1.0
# Keep the simulation running this long after the run, so the last messages reach the bag.
TAIL_S = 0.2
HOLD_GAIN_PER_S = 1.0
NS_PER_S = 1_000_000_000


@dataclass(frozen=True)
class State:
    t_ns: int
    x_m: float
    y_m: float
    z_m: float
    yaw_rad: float


@dataclass(frozen=True)
class Command:
    vx_body_mps: float
    vy_body_mps: float
    vz_mps: float
    yaw_rate_rps: float


def yaw_from_quaternion(w: float, x: float, y: float, z: float) -> float:
    """Heading of a Hamilton quaternion (w, x, y, z), ENU world, radians."""
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def _wrap(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def yaw_reference(s: Scenario, t_s: float) -> tuple[float, float]:
    """Wanted heading and its rate at run time t_s, for the scenario's yaw profile."""
    if s.yaw.profile == "sine":
        w = 2 * math.pi * s.yaw.freq_hz
        return s.yaw.amplitude_rad * math.sin(w * t_s), s.yaw.amplitude_rad * w * math.cos(w * t_s)
    if s.yaw.profile == "constant":
        return _wrap(s.yaw.rate_rps * t_s), s.yaw.rate_rps
    return 0.0, 0.0


def command(s: Scenario, state: State, start_xy: tuple[float, float], run_t_s: float | None) -> Command:
    """Setpoint while settling (run_t_s is None) or cruising."""
    vz = ALTITUDE_GAIN_PER_S * (ALTITUDE_M - state.z_m)
    if run_t_s is None:
        vx_w = HOLD_GAIN_PER_S * (start_xy[0] - state.x_m)
        vy_w = HOLD_GAIN_PER_S * (start_xy[1] - state.y_m)
        yaw_ref, yaw_rate_ff = 0.0, 0.0
    else:
        yaw_ref, yaw_rate_ff = yaw_reference(s, run_t_s)
        if s.yaw.profile == "constant":
            # The path curves with the heading, so there is no straight line to hold.
            vx_w = s.speed_mps * math.cos(state.yaw_rad)
            vy_w = s.speed_mps * math.sin(state.yaw_rad)
        else:
            vx_w = s.speed_mps
            vy_w = LATERAL_GAIN_PER_S * (start_xy[1] - state.y_m)
    yaw_rate = yaw_rate_ff + YAW_GAIN_PER_S * _wrap(yaw_ref - state.yaw_rad)
    c, sn = math.cos(state.yaw_rad), math.sin(state.yaw_rad)
    return Command(
        vx_body_mps=c * vx_w + sn * vy_w,
        vy_body_mps=-sn * vx_w + c * vy_w,
        vz_mps=vz,
        yaw_rate_rps=yaw_rate,
    )


def brake_command(state: State) -> Command:
    """BRAKE setpoint (docs/ARCHITECTURE.md): zero horizontal velocity and yaw rate, altitude held."""
    return Command(0.0, 0.0, ALTITUDE_GAIN_PER_S * (ALTITUDE_M - state.z_m), 0.0)


@dataclass(frozen=True)
class FlightTimes:
    run_start_ns: int
    run_end_ns: int


class FlightDriver:
    """Subscribes to ground-truth odometry and publishes twist setpoints over gz-transport."""

    def __init__(self, s: Scenario, start_xy: tuple[float, float], odom_topic: str, twist_topic: str) -> None:
        from gz.msgs10.odometry_pb2 import Odometry
        from gz.msgs10.twist_pb2 import Twist
        from gz.transport13 import Node

        self._s = s
        self._start_xy = start_xy
        self._twist_type = Twist
        self._node = Node()
        self._pub = self._node.advertise(twist_topic, Twist)
        self._lock = threading.Lock()
        self._done = threading.Event()
        self._first_ns: int | None = None
        self._run_start_ns: int | None = None
        self._run_end_ns: int | None = None
        self._last_cmd_ns = -NS_PER_S
        if not self._node.subscribe(Odometry, odom_topic, self._on_odometry):
            raise RuntimeError(f"cannot subscribe to {odom_topic}")

    def _on_odometry(self, msg) -> None:
        t_ns = msg.header.stamp.sec * NS_PER_S + msg.header.stamp.nsec
        p, q = msg.pose.position, msg.pose.orientation
        state = State(t_ns, p.x, p.y, p.z, yaw_from_quaternion(q.w, q.x, q.y, q.z))
        with self._lock:
            if self._done.is_set():
                return
            if self._first_ns is None:
                self._first_ns = t_ns
            if self._run_start_ns is None and t_ns - self._first_ns >= SETTLE_S * NS_PER_S:
                self._run_start_ns = t_ns
            run_t_s = None if self._run_start_ns is None else (t_ns - self._run_start_ns) / NS_PER_S
            if run_t_s is not None and run_t_s >= self._s.duration_s:
                if self._run_end_ns is None:
                    self._run_end_ns = t_ns
                    self._publish(Command(0.0, 0.0, 0.0, 0.0))
                if t_ns - self._run_end_ns >= TAIL_S * NS_PER_S:
                    self._done.set()
                return
            if t_ns - self._last_cmd_ns < COMMAND_PERIOD_S * NS_PER_S:
                return
            self._last_cmd_ns = t_ns
            self._publish(command(self._s, state, self._start_xy, run_t_s))

    def _publish(self, c: Command) -> None:
        msg = self._twist_type()
        msg.linear.x = c.vx_body_mps
        msg.linear.y = c.vy_body_mps
        msg.linear.z = c.vz_mps
        msg.angular.z = c.yaw_rate_rps
        self._pub.publish(msg)

    def wait(self, timeout_s: float) -> FlightTimes:
        """Block until the run has flown its duration; raise if wall time runs out."""
        deadline = time.monotonic() + timeout_s
        while not self._done.wait(0.5):
            if time.monotonic() > deadline:
                raise TimeoutError("flight did not finish in time; is the simulation running?")
        assert self._run_start_ns is not None and self._run_end_ns is not None
        return FlightTimes(self._run_start_ns, self._run_end_ns)

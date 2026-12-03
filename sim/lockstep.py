"""Gazebo in lockstep: start a world paused and advance it one camera period at a time.

`Plant` owns the Gazebo process, the IMU bridge to ROS, the twist setpoints
(the flight adapter's output) and the ground-truth odometry. Odometry stands
in for an autopilot's own estimate (decision 17) and is also what scoring
reads; it is never passed to the mantis bridge.

Each `step()` asks Gazebo for exactly STEP_NS of simulation and returns once
odometry for the new time has arrived, so nothing moves while the caller
(the bridge and the RTL) works.
"""

from __future__ import annotations

import os
import subprocess
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from sim.flight_driver import Command, State, yaw_from_quaternion
from sim.record import _start, _stop
from sim.world_builder import (
    CAMERA_TOPIC,
    CHASE_TOPIC,
    IMU_TOPIC,
    PHYSICS_STEP_S,
    TRUTH_TOPIC,
    TWIST_TOPIC,
    WORLD_NAME,
)

NS_PER_S = 1_000_000_000
STEP_NS = 2_000_000  # one camera frame at 500 Hz
STARTUP_TIMEOUT_S = 60.0
ODOM_TIMEOUT_S = 10.0
SERVICE_TIMEOUT_MS = 30_000
STEP_ATTEMPTS = 3


_plants_started = 0


def isolate(slot: int) -> None:
    """Give this process (and the ones it starts) its own ROS domain, so
    several runs can share the PC. Each Plant also gets its own gz-transport
    partition, so a Gazebo still shutting down cannot answer for the next one."""
    os.environ["ROS_DOMAIN_ID"] = str(10 + slot)


def _new_partition() -> None:
    global _plants_started
    _plants_started += 1
    os.environ["GZ_PARTITION"] = f"mantis_{os.getpid()}_{_plants_started}"


def _imu_bridge_config(path: Path) -> None:
    path.write_text(
        f'- ros_topic_name: "{IMU_TOPIC}"\n'
        f'  gz_topic_name: "{IMU_TOPIC}"\n'
        '  ros_type_name: "sensor_msgs/msg/Imu"\n'
        '  gz_type_name: "gz.msgs.IMU"\n'
        "  direction: GZ_TO_ROS\n"
        "  lazy: false\n"
        "  publisher_queue: 4000\n"
        "  subscriber_queue: 4000\n"
    )


@dataclass
class Frames:
    """Camera images kept for the demo video: stamps (ns) and pixels."""

    t_ns: list
    images: list


class Plant:
    def __init__(self, world_sdf: Path, out_dir: Path, capture: bool = False) -> None:
        from gz.msgs10.odometry_pb2 import Odometry
        from gz.msgs10.twist_pb2 import Twist
        from gz.transport13 import Node

        _new_partition()
        self._out = out_dir
        self._procs: dict[str, subprocess.Popen] = {}
        bridge_yaml = out_dir / "imu_bridge.yaml"
        _imu_bridge_config(bridge_yaml)
        self._procs["gazebo"] = _start(
            ["gz", "sim", "-s", "--headless-rendering", "-v", "2", str(world_sdf)], out_dir / "gazebo.log")
        self._procs["imu_bridge"] = _start(
            ["ros2", "run", "ros_gz_bridge", "parameter_bridge", "--ros-args", "-p", f"config_file:={bridge_yaml}"],
            out_dir / "imu_bridge.log")
        self._twist_type = Twist
        self._node = Node()
        self._pub = self._node.advertise(TWIST_TOPIC, Twist)
        self._lock = threading.Lock()
        self._cv = threading.Condition(self._lock)
        self._state: State | None = None
        self._max_t_ns = 0
        if not self._node.subscribe(Odometry, TRUTH_TOPIC, self._on_odometry):
            raise RuntimeError(f"cannot subscribe to {TRUTH_TOPIC}")
        self.camera = Frames([], [])
        self.chase = Frames([], [])
        if capture:
            from gz.msgs10.image_pb2 import Image

            self._node.subscribe(Image, CAMERA_TOPIC, lambda m: self._on_image(m, self.camera))
            self._node.subscribe(Image, CHASE_TOPIC, lambda m: self._on_image(m, self.chase))
        self.t_ns = 0
        self.retries = 0

    def _on_odometry(self, msg) -> None:
        t_ns = msg.header.stamp.sec * NS_PER_S + msg.header.stamp.nsec
        p, q = msg.pose.position, msg.pose.orientation
        with self._cv:
            self._state = State(t_ns, p.x, p.y, p.z, yaw_from_quaternion(q.w, q.x, q.y, q.z))
            self._max_t_ns = max(self._max_t_ns, t_ns)
            self._cv.notify_all()

    def _on_image(self, msg, frames: Frames) -> None:
        t_ns = msg.header.stamp.sec * NS_PER_S + msg.header.stamp.nsec
        channels = len(msg.data) // (msg.width * msg.height)
        image = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, channels).copy()
        with self._lock:
            frames.t_ns.append(t_ns)
            frames.images.append(image)

    def wait_ready(self) -> None:
        """Wait until Gazebo answers its control service (the world is loaded, paused)."""
        deadline = time.monotonic() + STARTUP_TIMEOUT_S
        while time.monotonic() < deadline:
            for name, proc in self._procs.items():
                if proc.poll() is not None:
                    raise RuntimeError(f"{name} exited early; see its log in {self._out}")
            # Setpoints published before the velocity controller has
            # subscribed are dropped; three Phase 5 runs flew no setpoint at all.
            if self._control(multi_step=0) and self._pub.has_connections():
                return
            time.sleep(0.5)
        raise TimeoutError("Gazebo did not come up, or its velocity controller never subscribed to the setpoints")

    def _control(self, multi_step: int) -> bool:
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.world_control_pb2 import WorldControl

        req = WorldControl()
        req.pause = True
        req.multi_step = multi_step
        ok, rep = self._node.request(f"/world/{WORLD_NAME}/control", req, WorldControl, Boolean, SERVICE_TIMEOUT_MS)
        return bool(ok and rep.data)

    def _log_tail(self) -> str:
        log = self._out / "gazebo.log"
        return log.read_text(errors="replace")[-2000:] if log.exists() else ""

    def send(self, c: Command) -> None:
        msg = self._twist_type()
        msg.linear.x = c.vx_body_mps
        msg.linear.y = c.vy_body_mps
        msg.linear.z = c.vz_mps
        msg.angular.z = c.yaw_rate_rps
        self._pub.publish(msg)

    def step(self) -> State:
        """Advance exactly one camera period and return the odometry at the new time."""
        target = self.t_ns + STEP_NS
        steps = round(STEP_NS / (PHYSICS_STEP_S * NS_PER_S))
        with self._lock:
            if self._max_t_ns > self.t_ns:
                raise RuntimeError(f"the world ran ahead to {self._max_t_ns} ns while paused at {self.t_ns} ns")
        for _ in range(STEP_ATTEMPTS):
            if self._control(multi_step=steps):
                break
            # gz-transport occasionally fails a request (13 times in one
            # 5,250-step run under load). If Gazebo stepped anyway, odometry
            # shows it, so wait as long as for any step before asking again;
            # a step doubled after all is caught by the check above.
            self.retries += 1
            with self._cv:
                if self._cv.wait_for(lambda: self._state is not None and self._state.t_ns >= target,
                                     ODOM_TIMEOUT_S):
                    break
        else:
            raise RuntimeError(f"Gazebo refused the step to {target} ns; gazebo.log ends:\n{self._log_tail()}")
        with self._cv:
            if not self._cv.wait_for(lambda: self._state is not None and self._state.t_ns >= target, ODOM_TIMEOUT_S):
                raise TimeoutError(f"no odometry for t = {target} ns")
            state = self._state
        if state.t_ns != target:
            raise RuntimeError(f"Gazebo stepped to {state.t_ns} ns, expected {target} ns")
        self.t_ns = target
        return state

    def close(self) -> None:
        for name in ("imu_bridge", "gazebo"):
            if name in self._procs:
                _stop(self._procs[name], name)

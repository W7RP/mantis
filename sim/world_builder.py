"""Build a Gazebo world for a scenario: scene, X3 with camera and IMU, event plugin.

Textures and clutter come from fixed seeds so every run of a scenario sees the
same scene; only the start jitter and the sensor seeds change with the run seed.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from sim.scenario_config import ALTITUDE_M, BOX_WIDTH_M, WALL_DISTANCE_M, Obstacle, Scenario

WORLD_NAME = "mantis"
MODEL_NAME = "x3"
X3_URI = "https://fuel.gazebosim.org/1.0/OpenRobotics/models/X3 UAV/4"

CAMERA_TOPIC = "/mantis/camera/image"
EVENT_TOPIC = "/mantis/camera/events"
IMU_TOPIC = "/mantis/imu"
TRUTH_TOPIC = "/mantis/ground_truth/odometry"
TWIST_TOPIC = "/X3/gazebo/command/twist"

PHYSICS_STEP_S = 0.001
CAMERA_RATE_HZ = 500
CAMERA_SIZE_PX = 128
CAMERA_HFOV_RAD = math.radians(60.0)
CAMERA_X_OFFSET_M = 0.15
IMU_RATE_HZ = 1000
TRUTH_RATE_HZ = 1000

CHASE_TOPIC = "/mantis/demo/chase"
# Behind and above base_link, pitched 0.25 rad down (x y z roll pitch yaw).
CHASE_POSE = "-3.0 0 1.0 0 0.25 0"
CHASE_HFOV_RAD = 1.2
CHASE_SIZE_PX = (640, 360)
CHASE_RATE_HZ = 25

# Event model: plugin default thresholds, threshold spread from v2e's default,
# and no refractory period so the measured rates are an upper bound.
EVENT_THRESHOLD = 0.15
EVENT_THRESHOLD_SIGMA = 0.03
EVENT_REFRACTORY_MS = 0.0

OBSTACLE_HEIGHT_M = 3.0
BOX_DEPTH_M = 0.5
WALL_HEIGHT_M = 6.0
WALL_THICKNESS_M = 0.2
GROUND_SIZE_M = 2 * WALL_DISTANCE_M + 4.0

TEXTURE_SEED = 20261129
CLUTTER_SEED = 6060
CLUTTER_COUNT = 40
CLUTTER_X_RANGE_M = (4.0, 28.0)
CLUTTER_ABS_Y_RANGE_M = (2.5, 20.0)

GROUND_TILE_M = 0.25
GROUND_TEXTURE_PX = 2048
WALL_TILE_M = 0.5
WALL_TILE_PX = 20
STRIPE_TEXTURE_PX = 256
STRIPE_PERIODS = 4
LOW_CONTRAST_LEVELS = (0.45, 0.55)


@dataclass(frozen=True)
class Textures:
    stripes: Path
    low_contrast: Path
    ground: Path
    wall: Path
    clutter: Path


def _tiles(rng: np.random.Generator, rows: int, cols: int, tile_px: int) -> np.ndarray:
    levels = rng.uniform(0.15, 0.85, size=(rows, cols))
    image = np.kron(levels, np.ones((tile_px, tile_px)))
    return np.round(image * 255).astype(np.uint8)


def _stripes(low: float, high: float) -> np.ndarray:
    period_px = STRIPE_TEXTURE_PX // STRIPE_PERIODS
    columns = (np.arange(STRIPE_TEXTURE_PX) // (period_px // 2)) % 2
    row = np.where(columns == 0, high, low)
    image = np.tile(row, (STRIPE_TEXTURE_PX, 1))
    return np.round(image * 255).astype(np.uint8)


def _write_png(path: Path, gray: np.ndarray) -> None:
    import cv2

    if not cv2.imwrite(str(path), np.dstack([gray, gray, gray])):
        raise OSError(f"could not write {path}")


def texture_paths(out_dir: Path) -> Textures:
    """Where write_textures puts each texture; nothing is written."""
    out_dir = out_dir.resolve()
    return Textures(
        stripes=out_dir / "stripes.png",
        low_contrast=out_dir / "low_contrast.png",
        ground=out_dir / "ground.png",
        wall=out_dir / "wall.png",
        clutter=out_dir / "clutter.png",
    )


def write_textures(out_dir: Path) -> Textures:
    """Write the scene textures as PNG files; the same files every time."""
    textures = texture_paths(out_dir)
    textures.ground.parent.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(TEXTURE_SEED)
    ground_cells = round(GROUND_SIZE_M / GROUND_TILE_M)
    tile_px = max(1, GROUND_TEXTURE_PX // ground_cells)
    _write_png(textures.stripes, _stripes(0.0, 1.0))
    _write_png(textures.low_contrast, _stripes(*LOW_CONTRAST_LEVELS))
    _write_png(textures.ground, _tiles(rng, ground_cells, ground_cells, tile_px))
    wall_cols = round(2 * WALL_DISTANCE_M / WALL_TILE_M)
    wall_rows = round(WALL_HEIGHT_M / WALL_TILE_M)
    _write_png(textures.wall, _tiles(rng, wall_rows, wall_cols, WALL_TILE_PX))
    _write_png(textures.clutter, _tiles(rng, 16, 16, 16))
    return textures


def start_position(s: Scenario, seed: int) -> tuple[float, float]:
    """Start offset in the ENU world, uniform in a disc of radius start_jitter_m."""
    rng = np.random.default_rng([seed, 1])
    radius = s.start_jitter_m * math.sqrt(rng.uniform())
    angle = rng.uniform(0.0, 2 * math.pi)
    return radius * math.cos(angle), radius * math.sin(angle)


def _material(texture: Path) -> str:
    return f"""
          <material>
            <diffuse>1 1 1 1</diffuse>
            <ambient>1 1 1 1</ambient>
            <pbr><metal>
              <albedo_map>{texture}</albedo_map>
              <roughness>1</roughness>
              <metalness>0</metalness>
            </metal></pbr>
          </material>"""


def _static_visual(name: str, x: float, y: float, z: float, yaw: float, geometry: str, texture: Path) -> str:
    # Visual only: Phase 2 records approaches without braking, and contact is
    # judged from ground truth, so a collision shape would only add a crash.
    return f"""
    <model name="{name}">
      <static>true</static>
      <pose>{x:.4f} {y:.4f} {z:.4f} 0 0 {yaw:.4f}</pose>
      <link name="link">
        <visual name="visual">
          <geometry>{geometry}</geometry>{_material(texture)}
        </visual>
      </link>
    </model>"""


def _obstacle(index: int, o: Obstacle, t: Textures) -> str:
    texture = t.low_contrast if o.texture == "low_contrast" else t.stripes
    if o.shape == "pole":
        geometry = f"<cylinder><radius>{o.diameter_m / 2:.4f}</radius><length>{OBSTACLE_HEIGHT_M}</length></cylinder>"
    else:
        geometry = f"<box><size>{BOX_DEPTH_M} {BOX_WIDTH_M} {OBSTACLE_HEIGHT_M}</size></box>"
    return _static_visual(f"obstacle_{index}", o.x_m, o.y_m, OBSTACLE_HEIGHT_M / 2, 0.0, geometry, texture)


def _walls(t: Textures) -> str:
    length = 2 * WALL_DISTANCE_M
    walls = []
    for i, (x, y, yaw) in enumerate(
        [(WALL_DISTANCE_M, 0, math.pi / 2), (-WALL_DISTANCE_M, 0, math.pi / 2), (0, WALL_DISTANCE_M, 0), (0, -WALL_DISTANCE_M, 0)]
    ):
        geometry = f"<box><size>{length} {WALL_THICKNESS_M} {WALL_HEIGHT_M}</size></box>"
        walls.append(_static_visual(f"wall_{i}", x, y, WALL_HEIGHT_M / 2, yaw, geometry, t.wall))
    return "".join(walls)


def _clutter(t: Textures) -> str:
    rng = np.random.default_rng(CLUTTER_SEED)
    items = []
    for i in range(CLUTTER_COUNT):
        x = rng.uniform(*CLUTTER_X_RANGE_M)
        y = rng.choice([-1.0, 1.0]) * rng.uniform(*CLUTTER_ABS_Y_RANGE_M)
        height = rng.uniform(0.5, 4.0)
        if rng.uniform() < 0.5:
            geometry = f"<cylinder><radius>{rng.uniform(0.05, 0.4):.3f}</radius><length>{height:.3f}</length></cylinder>"
        else:
            sx, sy = rng.uniform(0.2, 1.5, size=2)
            geometry = f"<box><size>{sx:.3f} {sy:.3f} {height:.3f}</size></box>"
        items.append(_static_visual(f"clutter_{i}", x, y, height / 2, rng.uniform(0, math.pi), geometry, t.clutter))
    return "".join(items)


def _rotor_plugins() -> str:
    rotors = [(0, "ccw"), (1, "ccw"), (2, "cw"), (3, "cw")]
    motors = "".join(
        f"""
      <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
        <robotNamespace>X3</robotNamespace>
        <jointName>X3/rotor_{i}_joint</jointName>
        <linkName>X3/rotor_{i}</linkName>
        <turningDirection>{direction}</turningDirection>
        <timeConstantUp>0.0125</timeConstantUp>
        <timeConstantDown>0.025</timeConstantDown>
        <maxRotVelocity>800.0</maxRotVelocity>
        <motorConstant>8.54858e-06</motorConstant>
        <momentConstant>0.016</momentConstant>
        <commandSubTopic>gazebo/command/motor_speed</commandSubTopic>
        <actuator_number>{i}</actuator_number>
        <rotorDragCoefficient>8.06428e-05</rotorDragCoefficient>
        <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
        <motorSpeedPubTopic>motor_speed/{i}</motorSpeedPubTopic>
        <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>
        <motorType>velocity</motorType>
      </plugin>"""
        for i, direction in rotors
    )
    rotor_config = "".join(
        f"""
          <rotor>
            <jointName>X3/rotor_{i}_joint</jointName>
            <forceConstant>8.54858e-06</forceConstant>
            <momentConstant>0.016</momentConstant>
            <direction>{1 if direction == "ccw" else -1}</direction>
          </rotor>"""
        for i, direction in rotors
    )
    return (
        motors
        + f"""
      <plugin filename="gz-sim-multicopter-control-system" name="gz::sim::systems::MulticopterVelocityControl">
        <robotNamespace>X3</robotNamespace>
        <commandSubTopic>gazebo/command/twist</commandSubTopic>
        <enableSubTopic>enable</enableSubTopic>
        <comLinkName>X3/base_link</comLinkName>
        <velocityGain>2.7 2.7 2.7</velocityGain>
        <attitudeGain>2 3 0.15</attitudeGain>
        <angularRateGain>0.4 0.52 0.18</angularRateGain>
        <maximumLinearAcceleration>2 2 2</maximumLinearAcceleration>
        <rotorConfiguration>{rotor_config}
        </rotorConfiguration>
      </plugin>"""
    )


def _chase_camera() -> str:
    # Demo video only: a camera behind and above the drone, tilted down so the
    # drone and the obstacle ahead are both in view. Nothing reads it but the
    # video script.
    return f"""
        <sensor name="chase_camera" type="camera">
          <pose>{CHASE_POSE}</pose>
          <camera>
            <horizontal_fov>{CHASE_HFOV_RAD}</horizontal_fov>
            <image><width>{CHASE_SIZE_PX[0]}</width><height>{CHASE_SIZE_PX[1]}</height><format>R8G8B8</format></image>
            <clip><near>0.1</near><far>100</far></clip>
          </camera>
          <always_on>true</always_on>
          <update_rate>{CHASE_RATE_HZ}</update_rate>
          <topic>{CHASE_TOPIC}</topic>
        </sensor>"""


def _drone(x: float, y: float, seed: int, chase_camera: bool = False) -> str:
    chase = _chase_camera() if chase_camera else ""
    return f"""
    <model name="{MODEL_NAME}">
      <pose>{x:.4f} {y:.4f} {ALTITUDE_M} 0 0 0</pose>
      <include merge="true">
        <uri>{X3_URI}</uri>
      </include>
      <link name="mantis_sensors">
        <pose relative_to="X3/base_link">0 0 0 0 0 0</pose>
        <inertial>
          <mass>0.001</mass>
          <inertia><ixx>1e-6</ixx><iyy>1e-6</iyy><izz>1e-6</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia>
        </inertial>
        <sensor name="event_source_camera" type="camera">
          <pose>{CAMERA_X_OFFSET_M} 0 0 0 0 0</pose>
          <camera>
            <horizontal_fov>{CAMERA_HFOV_RAD:.6f}</horizontal_fov>
            <image>
              <width>{CAMERA_SIZE_PX}</width>
              <height>{CAMERA_SIZE_PX}</height>
              <format>L8</format>
            </image>
            <clip><near>0.05</near><far>100</far></clip>
          </camera>
          <always_on>true</always_on>
          <update_rate>{CAMERA_RATE_HZ}</update_rate>
          <topic>{CAMERA_TOPIC}</topic>
          <plugin filename="EventCameraPlugin" name="event_camera_plugin::EventCameraPlugin">
            <camera_topic>{CAMERA_TOPIC}</camera_topic>
            <event_topic>{EVENT_TOPIC}</event_topic>
            <threshold_positive>{EVENT_THRESHOLD}</threshold_positive>
            <threshold_negative>{EVENT_THRESHOLD}</threshold_negative>
            <threshold_sigma>{EVENT_THRESHOLD_SIGMA}</threshold_sigma>
            <random_seed>{seed}</random_seed>
            <refractory_period_ms>{EVENT_REFRACTORY_MS}</refractory_period_ms>
            <log_epsilon>0.001</log_epsilon>
          </plugin>
        </sensor>
        <sensor name="imu" type="imu">
          <always_on>true</always_on>
          <update_rate>{IMU_RATE_HZ}</update_rate>
          <topic>{IMU_TOPIC}</topic>
        </sensor>{chase}
      </link>
      <joint name="mantis_sensors_joint" type="fixed">
        <parent>X3/base_link</parent>
        <child>mantis_sensors</child>
      </joint>{_rotor_plugins()}
      <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
        <dimensions>3</dimensions>
        <odom_topic>{TRUTH_TOPIC}</odom_topic>
        <odom_publish_frequency>{TRUTH_RATE_HZ}</odom_publish_frequency>
        <odom_frame>world</odom_frame>
        <robot_base_frame>{MODEL_NAME}</robot_base_frame>
      </plugin>
    </model>"""


def build_world(s: Scenario, seed: int, textures: Textures, chase_camera: bool = False) -> str:
    """The SDF text of the world for one run of a scenario; chase_camera adds the demo view."""
    x, y = start_position(s, seed)
    obstacles = "".join(_obstacle(i, o, textures) for i, o in enumerate(s.obstacles))
    clutter = _clutter(textures) if s.background == "cluttered" else ""
    ground = f"<plane><normal>0 0 1</normal><size>{GROUND_SIZE_M} {GROUND_SIZE_M}</size></plane>"
    return f"""<?xml version="1.0" ?>
<sdf version="1.9">
  <world name="{WORLD_NAME}">
    <physics name="1ms" type="ignored">
      <max_step_size>{PHYSICS_STEP_S}</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.7 0.8 0.9 1</background>
      <shadows>false</shadows>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.1 0.1 0.1 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground">
      <static>true</static>
      <link name="link">
        <collision name="collision"><geometry>{ground}</geometry></collision>
        <visual name="visual">
          <geometry>{ground}</geometry>{_material(textures.ground)}
        </visual>
      </link>
    </model>{_walls(textures)}{obstacles}{clutter}{_drone(x, y, seed, chase_camera)}
  </world>
</sdf>
"""

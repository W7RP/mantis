"""Load and check scenario configs (sim/scenarios/*/*.toml).

Geometry follows docs/SPEC.md: world frame ENU, the drone starts at the
origin facing +x, and left is +y. Run `python -m sim.scenario_config DIR`
to check every config in a directory.
"""

from __future__ import annotations

import math
import sys
import tomllib
from dataclasses import dataclass
from pathlib import Path

# CAL is a hover with rotation only, used to check the camera and gyro (sim/scenarios/calib/).
SCENES = ("S1", "S2", "S3", "S4", "S5", "S6", "S7", "CAL")
SHAPES = ("pole", "box")
TEXTURES = ("stripes", "low_contrast")
BACKGROUNDS = ("walls", "cluttered")
YAW_PROFILES = ("none", "sine", "constant")
FAULT_SOURCES = ("camera", "gyro", "both")
SIDES = ("left", "right")

SPEED_MIN_MPS = 1.5
SPEED_MAX_MPS = 4.0
ALTITUDE_M = 1.5
ACCEL_LIMIT_MPS2 = 2.0
POLE_DIAMETER_MIN_M = 0.2
POLE_DIAMETER_MAX_M = 0.4
BOX_WIDTH_M = 1.0
OBSTACLE_X_MIN_M = 12.0
OBSTACLE_X_MAX_M = 20.0
COLLISION_CLEARANCE_M = 0.5
NEAR_MISS_MIN_M = 0.9
NEAR_MISS_MAX_M = 1.5
S1_MAX_OFFSET_M = 0.1
S2_MIN_OFFSET_M = 0.2
SINE_AMPLITUDE_MAX_RAD = 0.4
# What the X3 under Gazebo's velocity controller can fly while holding altitude
# (decision 18): steady yaw to about 0.9 rad/s, sines to 0.3 Hz.
YAW_RATE_MAX_RPS = 0.9
YAW_ACCEL_MAX_RPS2 = 1.2
T_US_RANGE = 2**32
END_MARGIN_S = 2.0
WALL_DISTANCE_M = 60.0
# Alarm range at 4 m/s is about 5.2 m, so a run must end farther than this from a wall.
WALL_MARGIN_M = 6.0


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class Obstacle:
    shape: str
    x_m: float
    y_m: float
    diameter_m: float
    texture: str

    @property
    def half_width_m(self) -> float:
        return self.diameter_m / 2 if self.shape == "pole" else BOX_WIDTH_M / 2

    def clearance_m(self) -> float:
        """Distance from the straight path along +x to the obstacle's surface."""
        return abs(self.y_m) - self.half_width_m


@dataclass(frozen=True)
class Yaw:
    profile: str
    amplitude_rad: float
    freq_hz: float
    rate_rps: float

    def peak_accel_rps2(self) -> float:
        if self.profile == "sine":
            return self.amplitude_rad * (2 * math.pi * self.freq_hz) ** 2
        return 0.0

    def peak_rate_rps(self) -> float:
        if self.profile == "sine":
            return self.amplitude_rad * 2 * math.pi * self.freq_hz
        return abs(self.rate_rps)


@dataclass(frozen=True)
class Fault:
    source: str
    at_s: float


@dataclass(frozen=True)
class Scenario:
    id: str
    scene: str
    seeds: tuple[int, ...]
    duration_s: float
    t_offset_us: int
    speed_mps: float
    altitude_m: float
    start_jitter_m: float
    yaw: Yaw
    noise_rate_hz_per_px: float
    background: str
    obstacles: tuple[Obstacle, ...]
    fault: Fault | None
    dodge_side: str | None

    def on_collision_course(self) -> bool:
        return any(o.clearance_m() < COLLISION_CLEARANCE_M for o in self.obstacles)

    def expected(self) -> str:
        """The correct behaviour, as in the docs/VERIFICATION.md scenario table."""
        if self.fault is not None:
            return "brake"
        if self.scene == "S2":
            return f"dodge_{self.dodge_side}"
        return "alarm_in_time" if self.on_collision_course() else "no_action"


def _get(table: dict, key: str, kind: type | tuple[type, ...], where: str):
    if key not in table:
        raise ConfigError(f"{where}: missing '{key}'")
    value = table[key]
    if isinstance(value, bool) or not isinstance(value, kind):
        raise ConfigError(f"{where}: '{key}' has the wrong type")
    return value


def _choice(table: dict, key: str, allowed: tuple[str, ...], where: str) -> str:
    value = _get(table, key, str, where)
    if value not in allowed:
        raise ConfigError(f"{where}: '{key}' = {value!r}, expected one of {allowed}")
    return value


def _number(table: dict, key: str, where: str) -> float:
    value = float(_get(table, key, (int, float), where))
    if not math.isfinite(value):
        raise ConfigError(f"{where}: '{key}' is not finite")
    return value


def _parse_obstacle(table: dict, where: str) -> Obstacle:
    shape = _choice(table, "shape", SHAPES, where)
    diameter = _number(table, "diameter_m", where) if shape == "pole" else 0.0
    return Obstacle(
        shape=shape,
        x_m=_number(table, "x_m", where),
        y_m=_number(table, "y_m", where),
        diameter_m=diameter,
        texture=_choice(table, "texture", TEXTURES, where),
    )


def parse(data: dict, where: str) -> Scenario:
    drone = _get(data, "drone", dict, where)
    yaw_t = _get(data, "yaw", dict, where)
    sensor = _get(data, "sensor", dict, where)
    world = _get(data, "world", dict, where)
    profile = _choice(yaw_t, "profile", YAW_PROFILES, where)
    yaw = Yaw(
        profile=profile,
        amplitude_rad=_number(yaw_t, "amplitude_rad", where) if profile == "sine" else 0.0,
        freq_hz=_number(yaw_t, "freq_hz", where) if profile == "sine" else 0.0,
        rate_rps=_number(yaw_t, "rate_rps", where) if profile == "constant" else 0.0,
    )
    fault = None
    if "fault" in data:
        fault_t = _get(data, "fault", dict, where)
        fault = Fault(
            source=_choice(fault_t, "source", FAULT_SOURCES, where),
            at_s=_number(fault_t, "at_s", where),
        )
    dodge_side = None
    if "expect" in data:
        dodge_side = _choice(_get(data, "expect", dict, where), "dodge_side", SIDES, where)
    seeds = _get(data, "seeds", list, where)
    if not all(isinstance(s, int) and not isinstance(s, bool) for s in seeds):
        raise ConfigError(f"{where}: seeds must be integers")
    obstacles = tuple(
        _parse_obstacle(o, f"{where} obstacle {i}")
        for i, o in enumerate(data.get("obstacle", []))
    )
    return Scenario(
        id=_get(data, "id", str, where),
        scene=_choice(data, "scene", SCENES, where),
        seeds=tuple(seeds),
        duration_s=_number(data, "duration_s", where),
        t_offset_us=int(_get(data, "t_offset_us", int, where)) if "t_offset_us" in data else 0,
        speed_mps=_number(drone, "speed_mps", where),
        altitude_m=_number(drone, "altitude_m", where),
        start_jitter_m=_number(drone, "start_jitter_m", where),
        yaw=yaw,
        noise_rate_hz_per_px=_number(sensor, "noise_rate_hz_per_px", where),
        background=_choice(world, "background", BACKGROUNDS, where),
        obstacles=obstacles,
        fault=fault,
        dodge_side=dodge_side,
    )


def min_duration_s(s: Scenario) -> float:
    """Time to reach cruise speed, pass the farthest obstacle, plus a margin."""
    if s.speed_mps == 0:
        return END_MARGIN_S
    ramp_s = s.speed_mps / ACCEL_LIMIT_MPS2
    ramp_m = s.speed_mps * ramp_s / 2
    far_m = max((o.x_m for o in s.obstacles), default=0.0)
    return ramp_s + max(far_m - ramp_m, 0.0) / s.speed_mps + END_MARGIN_S


def reach_m(s: Scenario) -> float:
    """Farthest the drone gets from the origin, ignoring start jitter."""
    if s.yaw.profile == "constant" and s.speed_mps > 0:
        return 2 * s.speed_mps / abs(s.yaw.rate_rps)
    ramp_s = min(s.speed_mps / ACCEL_LIMIT_MPS2, s.duration_s)
    return s.speed_mps * ramp_s / 2 + s.speed_mps * (s.duration_s - ramp_s)


def _clearance_span(s: Scenario, o: Obstacle) -> tuple[float, float]:
    """Lowest and highest clearance once the start jitter is applied."""
    return o.clearance_m() - s.start_jitter_m, o.clearance_m() + s.start_jitter_m


def _check_ranges(s: Scenario) -> list[str]:
    errors = []
    if s.scene == "CAL":
        if s.speed_mps != 0:
            errors.append("a CAL run hovers, so its speed must be 0")
    elif not SPEED_MIN_MPS <= s.speed_mps <= SPEED_MAX_MPS:
        errors.append(f"speed {s.speed_mps} m/s outside {SPEED_MIN_MPS} to {SPEED_MAX_MPS}")
    if not math.isclose(s.altitude_m, ALTITUDE_M):
        errors.append(f"altitude {s.altitude_m} m, expected {ALTITUDE_M}")
    if not s.seeds or len(set(s.seeds)) != len(s.seeds):
        errors.append("seeds must be a non-empty list with no repeats")
    if s.noise_rate_hz_per_px < 0 or s.start_jitter_m < 0:
        errors.append("noise rate and start jitter must not be negative")
    if not 0 <= s.t_offset_us < T_US_RANGE:
        errors.append("t_offset_us must fit in 32 bits")
    if s.duration_s < min_duration_s(s):
        errors.append(f"duration {s.duration_s} s shorter than {min_duration_s(s):.1f} s needed")
    if s.yaw.profile == "sine" and not 0 < s.yaw.amplitude_rad <= SINE_AMPLITUDE_MAX_RAD:
        errors.append(f"sine amplitude must be in (0, {SINE_AMPLITUDE_MAX_RAD}] rad")
    if s.yaw.peak_rate_rps() > YAW_RATE_MAX_RPS:
        errors.append(f"peak yaw rate above {YAW_RATE_MAX_RPS} rad/s")
    if s.yaw.peak_accel_rps2() > YAW_ACCEL_MAX_RPS2:
        errors.append(f"peak yaw acceleration above {YAW_ACCEL_MAX_RPS2} rad/s^2")
    for o in s.obstacles:
        if not OBSTACLE_X_MIN_M <= o.x_m <= OBSTACLE_X_MAX_M:
            errors.append(f"obstacle x {o.x_m} m outside {OBSTACLE_X_MIN_M} to {OBSTACLE_X_MAX_M}")
        if o.shape == "pole" and not POLE_DIAMETER_MIN_M <= o.diameter_m <= POLE_DIAMETER_MAX_M:
            errors.append(f"pole diameter {o.diameter_m} m out of range")
        low, high = _clearance_span(s, o)
        if low < NEAR_MISS_MIN_M and high >= COLLISION_CLEARANCE_M:
            errors.append(f"obstacle clearance {low:.2f} to {high:.2f} m reaches the unused band")
    if reach_m(s) + s.start_jitter_m > WALL_DISTANCE_M - WALL_MARGIN_M:
        errors.append(f"run reaches {reach_m(s):.1f} m, within {WALL_MARGIN_M} m of the walls")
    if s.fault is not None and not 0 < s.fault.at_s < s.duration_s:
        errors.append("fault time must fall inside the run")
    return errors


def _check_scene(s: Scenario) -> list[str]:
    errors = []
    if s.yaw.profile == "constant" and s.obstacles:
        errors.append("a constant-yaw run curves, so it may not have obstacles")
    if (s.scene == "S7") != (s.fault is not None):
        errors.append("a fault belongs in S7 only, and S7 needs one")
    if (s.scene == "S2") != (s.dodge_side is not None):
        errors.append("expect.dodge_side belongs in S2 only, and S2 needs it")
    if s.scene in ("S1", "S2", "S3", "S5") and not s.obstacles:
        errors.append(f"{s.scene} needs an obstacle")
    if s.scene in ("S1", "S2", "S3", "S7") and s.yaw.profile != "none":
        errors.append(f"{s.scene} flies without yaw")
    if s.scene == "S1":
        if not s.on_collision_course() or any(abs(o.y_m) > S1_MAX_OFFSET_M for o in s.obstacles):
            errors.append("S1 needs an obstacle straight ahead")
    if s.scene == "S2":
        if len(s.obstacles) != 1 or not s.on_collision_course():
            errors.append("S2 needs one obstacle on a collision course")
        elif abs(s.obstacles[0].y_m) < S2_MIN_OFFSET_M:
            errors.append(f"S2 obstacle must be offset at least {S2_MIN_OFFSET_M} m")
        else:
            clearer = "right" if s.obstacles[0].y_m > 0 else "left"
            if s.dodge_side != clearer:
                errors.append(f"S2 dodge_side should be {clearer}")
    if s.scene == "S3":
        spans = [_clearance_span(s, o) for o in s.obstacles]
        if not spans or any(not (NEAR_MISS_MIN_M <= lo and hi <= NEAR_MISS_MAX_M) for lo, hi in spans):
            errors.append("S3 obstacles must be near misses")
    if s.scene == "S4":
        if s.yaw.profile == "none":
            errors.append("S4 must yaw")
        if any(_clearance_span(s, o)[0] < NEAR_MISS_MAX_M for o in s.obstacles):
            errors.append(f"S4 obstacles must clear the path by {NEAR_MISS_MAX_M} m")
    if s.scene == "S5" and (s.yaw.profile != "sine" or not s.on_collision_course()):
        errors.append("S5 yaws (sine) while on a collision course")
    if s.scene == "S6" and s.background != "cluttered" and all(
        o.texture != "low_contrast" for o in s.obstacles
    ):
        errors.append("S6 needs a cluttered background or a low-contrast obstacle")
    if s.scene != "S6" and (
        s.background == "cluttered" or any(o.texture == "low_contrast" for o in s.obstacles)
    ):
        errors.append("cluttered backgrounds and low-contrast textures belong in S6")
    if s.scene == "CAL" and (s.obstacles or s.yaw.profile == "none" or s.fault or s.dodge_side):
        errors.append("CAL rotates in place with no obstacle, fault or expected dodge")
    if s.scene == "S7" and s.obstacles:
        errors.append("S7 has no obstacle, so BRAKE can only come from the fault")
    return errors


def check(s: Scenario) -> list[str]:
    """Every rule the scenario breaks; empty when it is valid."""
    return _check_ranges(s) + _check_scene(s)


def load(path: Path) -> Scenario:
    with path.open("rb") as f:
        data = tomllib.load(f)
    scenario = parse(data, str(path))
    if scenario.id != path.stem:
        raise ConfigError(f"{path}: id {scenario.id!r} does not match the file name")
    return scenario


def load_dir(directory: Path) -> list[Scenario]:
    """Load and check every config in a directory; raise on the first bad file."""
    scenarios = []
    for path in sorted(directory.glob("*.toml")):
        scenario = load(path)
        errors = check(scenario)
        if errors:
            raise ConfigError(f"{path}: " + "; ".join(errors))
        scenarios.append(scenario)
    if not scenarios:
        raise ConfigError(f"{directory}: no scenario configs")
    return scenarios


def main(argv: list[str]) -> int:
    if len(argv) != 2:
        print("usage: python -m sim.scenario_config DIR", file=sys.stderr)
        return 2
    try:
        scenarios = load_dir(Path(argv[1]))
    except (ConfigError, OSError, tomllib.TOMLDecodeError) as exc:
        print(f"FAIL {exc}", file=sys.stderr)
        return 1
    for s in scenarios:
        print(f"{s.id:32s} {s.scene}  {s.expected():15s} seeds={len(s.seeds)}  {s.duration_s:5.1f} s"
              f"  reach {reach_m(s):4.1f} m")
    for scene in SCENES:
        chosen = [s for s in scenarios if s.scene == scene]
        runs = sum(len(s.seeds) for s in chosen)
        minutes = sum(s.duration_s * len(s.seeds) for s in chosen) / 60
        print(f"{scene}: {len(chosen)} configs, {runs} runs, {minutes:.2f} min")
    print(f"OK {len(scenarios)} configs, {sum(len(s.seeds) for s in scenarios)} runs")
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))

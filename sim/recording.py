"""Replay loader for recordings made by sim.record.

`load` reads a bag into NumPy arrays exactly as recorded (ideal gyro, plugin
events, every frame if asked). `sensor_stream` then adds the seeded sensor
models from docs/SPEC.md (gyro noise and bias, background events), converts
to the RTL formats, and is what the model, testbenches and bridge replay.
Both are pure functions of the bag and the seed, so every replay is identical.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass, fields
from pathlib import Path

import numpy as np

from sim.frames import body_flu_to_optical, to_q4_12
from sim.scenario_config import BOX_WIDTH_M, Scenario
from sim.world_builder import (
    BOX_DEPTH_M,
    CAMERA_RATE_HZ,
    CAMERA_SIZE_PX,
    CAMERA_TOPIC,
    EVENT_TOPIC,
    IMU_RATE_HZ,
    IMU_TOPIC,
    TRUTH_RATE_HZ,
    TRUTH_TOPIC,
    WALL_DISTANCE_M,
    WALL_THICKNESS_M,
    build_world,
    texture_paths,
)

REPO_ROOT = Path(__file__).resolve().parents[1]
NS_PER_S = 1_000_000_000
NS_PER_US = 1_000
T_US_RANGE = 2**32
GYRO_NOISE_RADPS = 0.005
GYRO_BIAS_SIGMA_RADPS = 0.005

EVENT_DTYPE = np.dtype([("t_ns", "<i8"), ("x", "u1"), ("y", "u1"), ("pol", "u1")])
STREAM_EVENT_DTYPE = np.dtype([("t_us", "<u4"), ("x", "u1"), ("y", "u1"), ("pol", "u1")])

PERIOD_NS = {
    EVENT_TOPIC: NS_PER_S // CAMERA_RATE_HZ,
    CAMERA_TOPIC: NS_PER_S // CAMERA_RATE_HZ,
    IMU_TOPIC: NS_PER_S // IMU_RATE_HZ,
    TRUTH_TOPIC: NS_PER_S // TRUTH_RATE_HZ,
}

# Seed streams, so the gyro and noise draws never share random numbers.
_GYRO_STREAM = 2
_NOISE_STREAM = 3


class RecordingError(ValueError):
    pass


@dataclass(frozen=True)
class Gaps:
    """Message continuity of one topic inside the run window."""

    expected: int
    received: int
    missing: int
    duplicate_or_reordered: int
    largest_gap_ns: int


@dataclass(frozen=True)
class Recording:
    meta: dict
    batch_t_ns: np.ndarray
    batch_counts: np.ndarray
    events: np.ndarray
    gyro_t_ns: np.ndarray
    gyro_body_flu_radps: np.ndarray
    truth_t_ns: np.ndarray
    truth_pos_enu_m: np.ndarray
    truth_quat_wxyz: np.ndarray
    frame_t_ns: np.ndarray
    frames: np.ndarray | None
    stamps: dict[str, np.ndarray]

    @property
    def run_window_ns(self) -> tuple[int, int]:
        return int(self.meta["run_start_ns"]), int(self.meta["run_end_ns"])


@dataclass(frozen=True)
class SensorStream:
    """What the accelerator receives, in RTL formats (docs/ARCHITECTURE.md)."""

    events: np.ndarray
    heartbeat_t_us: np.ndarray
    lost_batch_t_us: np.ndarray
    gyro_t_us: np.ndarray
    gyro_q4_12: np.ndarray
    seed: int


def decode_event_array(data: bytes) -> tuple[int, np.ndarray]:
    """Frame stamp (ns) and events of one CDR-serialised EventArray message.

    Faster than rclpy for millions of events. Layout: std_msgs/Header, width,
    height, then a sequence of {uint32 x, uint32 y, int64 t_ns, bool polarity}
    with XCDR1 alignment counted from the end of the 4-byte encapsulation.
    """
    if data[:2] != b"\x00\x01":
        raise RecordingError("EventArray is not little-endian CDR")
    body = memoryview(data)[4:]
    sec, nanosec, name_len = np.frombuffer(body[:12], "<i4").astype(np.int64)
    stamp_ns = int(sec) * NS_PER_S + int(nanosec)
    pos = 12 + int(name_len)
    pos = (pos + 3) & ~3
    count = int(np.frombuffer(body[pos + 8 : pos + 12], "<u4")[0])
    pos += 12
    out = np.empty(count, EVENT_DTYPE)
    if count == 0:
        return stamp_ns, out
    raw = np.frombuffer(body, np.uint8)
    x = np.empty(count, np.uint32)
    y = np.empty(count, np.uint32)
    pol = np.empty(count, np.uint8)
    first = 0
    if pos % 8 == 0:
        # An element starting on an 8-byte boundary needs no padding before t_ns.
        x[0] = np.frombuffer(raw[pos : pos + 4], "<u4")[0]
        y[0] = np.frombuffer(raw[pos + 4 : pos + 8], "<u4")[0]
        out["t_ns"][0] = np.frombuffer(raw[pos + 8 : pos + 16], "<i8")[0]
        pol[0] = raw[pos + 16]
        pos += 20
        first = 1
    rest = count - first
    if rest:
        stride = 24
        need = pos + rest * stride
        block = raw[pos:need] if need <= raw.size else np.concatenate([raw[pos:], np.zeros(need - raw.size, np.uint8)])
        block = block.reshape(rest, stride)
        x[first:] = block[:, 0:4].copy().view("<u4")[:, 0]
        y[first:] = block[:, 4:8].copy().view("<u4")[:, 0]
        out["t_ns"][first:] = block[:, 12:20].copy().view("<i8")[:, 0]
        pol[first:] = block[:, 20]
    if x.max() >= CAMERA_SIZE_PX or y.max() >= CAMERA_SIZE_PX or pol.max() > 1:
        raise RecordingError("event outside the 128 x 128 sensor or bad polarity")
    out["x"], out["y"], out["pol"] = x, y, pol
    return stamp_ns, out


def find_gaps(stamps_ns: np.ndarray, period_ns: int, window_ns: tuple[int, int]) -> Gaps:
    """Count samples missing from a stream that should arrive every period_ns.

    Stamps are in arrival order; reordering and duplicates are counted apart
    and do not inflate the missing count.
    """
    start, end = window_ns
    inside = stamps_ns[(stamps_ns >= start) & (stamps_ns <= end)]
    expected = (end - start) // period_ns + 1
    if inside.size == 0:
        return Gaps(expected, 0, expected, 0, end - start)
    bad_order = int(np.count_nonzero(np.diff(inside) <= 0))
    unique = np.unique(inside)
    steps = np.diff(unique)
    missing_inside = int(np.sum(np.round(steps / period_ns).astype(np.int64) - 1)) if steps.size else 0
    head = int(round((unique[0] - start) / period_ns))
    tail = int(round((end - unique[-1]) / period_ns))
    largest = int(steps.max()) if steps.size else 0
    return Gaps(expected, int(inside.size), missing_inside + head + tail, bad_order, largest)


def lost_runs(lost_t_ns: np.ndarray, period_ns: int) -> list[tuple[int, int]]:
    """Group lost sample times into runs of consecutive periods: (first time, length)."""
    runs: list[tuple[int, int]] = []
    for t in np.sort(lost_t_ns):
        if runs and t == runs[-1][0] + runs[-1][1] * period_ns:
            runs[-1] = (runs[-1][0], runs[-1][1] + 1)
        else:
            runs.append((int(t), 1))
    return runs


def _stamp_ns(header) -> int:
    return header.stamp.sec * NS_PER_S + header.stamp.nanosec


def load(path: Path, *, frames: bool = False) -> Recording:
    """Read a recording directory (meta.json and bag/) into arrays."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    path = Path(path)
    meta = json.loads((path / "meta.json").read_text())
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path / "bag"), storage_id="mcap"),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    missing = [t for t in PERIOD_NS if t not in types]
    if missing:
        raise RecordingError(f"{path}: bag lacks {missing}")
    imu_type, odom_type, image_type = (get_message(types[t]) for t in (IMU_TOPIC, TRUTH_TOPIC, CAMERA_TOPIC))

    batch_t, batch_events = [], []
    gyro_t, gyro = [], []
    truth_t, truth_p, truth_q = [], [], []
    frame_t, frame_list = [], []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == EVENT_TOPIC:
            stamp, ev = decode_event_array(data)
            batch_t.append(stamp)
            batch_events.append(ev)
        elif topic == IMU_TOPIC:
            m = deserialize_message(data, imu_type)
            gyro_t.append(_stamp_ns(m.header))
            gyro.append((m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z))
        elif topic == TRUTH_TOPIC:
            m = deserialize_message(data, odom_type)
            p, q = m.pose.pose.position, m.pose.pose.orientation
            truth_t.append(_stamp_ns(m.header))
            truth_p.append((p.x, p.y, p.z))
            truth_q.append((q.w, q.x, q.y, q.z))
        elif topic == CAMERA_TOPIC:
            m = deserialize_message(data, image_type)
            frame_t.append(_stamp_ns(m.header))
            if frames:
                if m.encoding != "mono8" or m.width != CAMERA_SIZE_PX or m.height != CAMERA_SIZE_PX:
                    raise RecordingError(f"unexpected image {m.encoding} {m.width}x{m.height}")
                frame_list.append(np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, : m.width])

    def order(t: list[int]) -> np.ndarray:
        return np.argsort(np.asarray(t, np.int64), kind="stable")

    b_order = order(batch_t)
    events = np.concatenate([batch_events[i] for i in b_order]) if batch_events else np.empty(0, EVENT_DTYPE)
    events = events[np.argsort(events["t_ns"], kind="stable")]
    g_order, t_order, f_order = order(gyro_t), order(truth_t), order(frame_t)
    return Recording(
        meta=meta,
        batch_t_ns=np.asarray(batch_t, np.int64)[b_order],
        batch_counts=np.asarray([batch_events[i].size for i in b_order], np.int64),
        events=events,
        gyro_t_ns=np.asarray(gyro_t, np.int64)[g_order],
        gyro_body_flu_radps=np.asarray(gyro, np.float64).reshape(-1, 3)[g_order],
        truth_t_ns=np.asarray(truth_t, np.int64)[t_order],
        truth_pos_enu_m=np.asarray(truth_p, np.float64).reshape(-1, 3)[t_order],
        truth_quat_wxyz=np.asarray(truth_q, np.float64).reshape(-1, 4)[t_order],
        frame_t_ns=np.asarray(frame_t, np.int64)[f_order],
        frames=np.stack([frame_list[i] for i in f_order]) if frames and frame_list else None,
        stamps={
            EVENT_TOPIC: np.asarray(batch_t, np.int64),
            CAMERA_TOPIC: np.asarray(frame_t, np.int64),
            IMU_TOPIC: np.asarray(gyro_t, np.int64),
            TRUTH_TOPIC: np.asarray(truth_t, np.int64),
        },
    )


def gaps(rec: Recording) -> dict[str, Gaps]:
    """Lost, duplicated or reordered messages per topic in the run window.

    Stamps are taken in arrival order, so reordering in the bag shows up too.
    """
    return {topic: find_gaps(rec.stamps[topic], PERIOD_NS[topic], rec.run_window_ns) for topic in PERIOD_NS}


def background_events(t_start_ns: int, t_end_ns: int, rate_hz_per_px: float, seed: int) -> np.ndarray:
    """Seeded uniform background activity on every pixel, sorted by time."""
    rng = np.random.default_rng([seed, _NOISE_STREAM])
    duration_s = (t_end_ns - t_start_ns) / NS_PER_S
    count = int(rng.poisson(rate_hz_per_px * CAMERA_SIZE_PX * CAMERA_SIZE_PX * duration_s))
    out = np.empty(count, EVENT_DTYPE)
    out["t_ns"] = np.sort(rng.integers(t_start_ns, t_end_ns, size=count, endpoint=True))
    out["x"] = rng.integers(0, CAMERA_SIZE_PX, size=count)
    out["y"] = rng.integers(0, CAMERA_SIZE_PX, size=count)
    out["pol"] = rng.integers(0, 2, size=count)
    return out


def gyro_model(ideal_radps: np.ndarray, seed: int) -> tuple[np.ndarray, np.ndarray]:
    """Add the SPEC gyro errors: one constant bias per run plus white noise."""
    rng = np.random.default_rng([seed, _GYRO_STREAM])
    bias = rng.normal(0.0, GYRO_BIAS_SIGMA_RADPS, size=3)
    noisy = ideal_radps + bias + rng.normal(0.0, GYRO_NOISE_RADPS, size=ideal_radps.shape)
    return noisy, bias


def to_t_us(t_ns: np.ndarray, t0_ns: int, t_offset_us: int) -> np.ndarray:
    """Sim time to the 32-bit wrapping microsecond clock, starting at t_offset_us at t0_ns."""
    rel_us = (t_ns - t0_ns) // NS_PER_US
    return ((rel_us + t_offset_us) % T_US_RANGE).astype(np.uint32)


def sensor_stream(rec: Recording, s: Scenario, *, end_ns: int | None = None) -> SensorStream:
    """Run-window sensor data with the seeded sensor models, in RTL formats.

    The microsecond clock is zero (plus the scenario's t_offset_us) at the run
    start. end_ns cuts the stream early, e.g. at contact. Heartbeats follow the
    camera's fixed period, because the camera rendered every frame even when
    its event message was lost; lost batches are listed so users can skip them.
    """
    seed = int(rec.meta["seed"])
    start, end = rec.run_window_ns
    if end_ns is not None:
        end = min(end, end_ns)
    in_run = (rec.events["t_ns"] > start) & (rec.events["t_ns"] <= end)
    noise = background_events(start + 1, end, s.noise_rate_hz_per_px, seed)
    merged = np.concatenate([rec.events[in_run], noise])
    merged = merged[np.argsort(merged["t_ns"], kind="stable")]
    events = np.empty(merged.size, STREAM_EVENT_DTYPE)
    events["t_us"] = to_t_us(merged["t_ns"], start, s.t_offset_us)
    events["x"], events["y"], events["pol"] = merged["x"], merged["y"], merged["pol"]

    g_in = (rec.gyro_t_ns >= start) & (rec.gyro_t_ns <= end)
    noisy_body, _ = gyro_model(rec.gyro_body_flu_radps, seed)
    period_ns = PERIOD_NS[EVENT_TOPIC]
    # Gazebo renders on multiples of the camera period counted from sim time zero.
    hb = np.arange((start // period_ns + 1) * period_ns, end + 1, period_ns, dtype=np.int64)
    lost = np.setdiff1d(hb, rec.batch_t_ns)
    return SensorStream(
        events=events,
        heartbeat_t_us=to_t_us(hb, start, s.t_offset_us),
        lost_batch_t_us=to_t_us(lost, start, s.t_offset_us),
        gyro_t_us=to_t_us(rec.gyro_t_ns[g_in], start, s.t_offset_us),
        gyro_q4_12=to_q4_12(body_flu_to_optical(noisy_body[g_in])),
        seed=seed,
    )


def digest(obj: Recording | SensorStream) -> str:
    """SHA-256 over every array and the metadata, for replay comparisons."""
    h = hashlib.sha256()
    for f in fields(obj):
        value = getattr(obj, f.name)
        h.update(f.name.encode())
        if isinstance(value, np.ndarray):
            h.update(str(value.dtype).encode() + str(value.shape).encode())
            h.update(np.ascontiguousarray(value).tobytes())
        elif isinstance(value, dict):
            for key in sorted(value):
                item = value[key]
                h.update(key.encode())
                h.update(item.tobytes() if isinstance(item, np.ndarray) else json.dumps(item, sort_keys=True).encode())
        elif value is None:
            h.update(b"none")
        else:
            h.update(json.dumps(value, sort_keys=True).encode())
    return h.hexdigest()


def contact_time_ns(rec: Recording, s: Scenario, footprint_radius_m: float) -> int | None:
    """First ground-truth time the X3's footprint touches an obstacle or a wall, if ever."""
    xy = rec.truth_pos_enu_m[:, :2]
    hit = np.zeros(len(xy), bool)
    for o in s.obstacles:
        dx, dy = xy[:, 0] - o.x_m, xy[:, 1] - o.y_m
        if o.shape == "pole":
            dist = np.hypot(dx, dy) - o.diameter_m / 2
        else:
            ox = np.maximum(np.abs(dx) - BOX_DEPTH_M / 2, 0.0)
            oy = np.maximum(np.abs(dy) - BOX_WIDTH_M / 2, 0.0)
            dist = np.hypot(ox, oy)
        hit |= dist < footprint_radius_m
    wall_face_m = WALL_DISTANCE_M - WALL_THICKNESS_M / 2
    hit |= np.abs(xy).max(axis=1) > wall_face_m - footprint_radius_m
    start, _ = rec.run_window_ns
    hit &= rec.truth_t_ns >= start
    return int(rec.truth_t_ns[np.argmax(hit)]) if hit.any() else None


def unwrap_t_us(t_us: np.ndarray) -> np.ndarray:
    """Undo 32-bit wraps in a time-ordered microsecond clock."""
    t = t_us.astype(np.int64)
    return t + T_US_RANGE * np.cumsum(np.r_[0, np.diff(t) < 0])


def batch_counts(stream: SensorStream) -> np.ndarray:
    """Events in each camera batch: those after the previous heartbeat, up to this one."""
    if stream.heartbeat_t_us.size == 0:
        return np.zeros(0, np.int64)
    # Measure both clocks from one reference, the clock value at the run start,
    # so a wrap is handled even when no event falls before it.
    ref = int(stream.heartbeat_t_us[0]) - NS_PER_S // CAMERA_RATE_HZ // NS_PER_US
    hb = (stream.heartbeat_t_us.astype(np.int64) - ref) % T_US_RANGE
    t = (stream.events["t_us"].astype(np.int64) - ref) % T_US_RANGE
    index = np.searchsorted(hb, t, side="left")
    return np.bincount(index[index < hb.size], minlength=hb.size)


def batch_rates(stream: SensorStream) -> np.ndarray:
    """Events per second in each camera batch."""
    period_s = 1.0 / CAMERA_RATE_HZ
    return batch_counts(stream) / period_s


def load_run(path: Path, *, frames: bool = False) -> tuple[Recording, Scenario, SensorStream]:
    """Load a recording, its scenario, and its sensor stream cut at contact."""
    from sim.scenario_config import load as load_scenario
    from sim.x3_size import X3_FOOTPRINT_RADIUS_M

    rec = load(path, frames=frames)
    s = load_scenario(REPO_ROOT / rec.meta["config"])
    if hashlib.sha256((REPO_ROOT / rec.meta["config"]).read_bytes()).hexdigest() != rec.meta["config_sha256"]:
        raise RecordingError(f"{path}: {rec.meta['config']} changed since it was recorded")
    # Catches scene changes in world_builder too (walls, textures, sensors).
    world = build_world(s, int(rec.meta["seed"]), texture_paths(REPO_ROOT / "build" / "textures"))
    if world != (Path(path) / "world.sdf").read_text():
        raise RecordingError(f"{path}: the world it was recorded in differs from what world_builder builds now")
    return rec, s, sensor_stream(rec, s, end_ns=contact_time_ns(rec, s, X3_FOOTPRINT_RADIUS_M))


def main(argv: list[str] | None = None) -> int:
    """Print the digests and message gaps of each recording given."""
    import sys

    paths = [Path(p) for p in (argv if argv is not None else sys.argv[1:])]
    if not paths:
        print("usage: python -m sim.recording RECORDING_DIR...", file=sys.stderr)
        return 2
    for path in paths:
        rec, _, stream = load_run(path)
        print(f"{path.name} recording {digest(rec)} stream {digest(stream)}")
        for topic, g in gaps(rec).items():
            print(f"  {topic:32s} expected {g.expected:6d} received {g.received:6d} missing {g.missing:4d} "
                  f"reordered {g.duplicate_or_reordered:3d} largest gap {g.largest_gap_ns / 1e6:.0f} ms")
    return 0


def rate_summary(rates_per_s: np.ndarray) -> dict[str, float]:
    if rates_per_s.size == 0:
        return {"batches": 0, "mean": math.nan, "p99": math.nan, "peak": math.nan}
    return {
        "batches": int(rates_per_s.size),
        "mean": float(rates_per_s.mean()),
        "p99": float(np.percentile(rates_per_s, 99)),
        "peak": float(rates_per_s.max()),
    }


if __name__ == "__main__":
    raise SystemExit(main())

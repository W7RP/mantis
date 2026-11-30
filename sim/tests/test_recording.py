import math
import struct

import numpy as np
import pytest

from sim.flight_driver import State, command
from sim.frames import body_flu_to_optical, to_q4_12
from sim.recording import (
    Recording,
    contact_time_ns,
    sensor_stream,
    EVENT_DTYPE,
    STREAM_EVENT_DTYPE,
    SensorStream,
    background_events,
    batch_counts,
    decode_event_array,
    find_gaps,
    gyro_model,
    to_t_us,
)
from sim.scenario_config import parse
from sim.world_builder import WALL_DISTANCE_M

MS = 1_000_000


def cdr_event_array(stamp_ns, frame_id, events):
    """Serialise an EventArray by hand, with XCDR1 alignment after the 4-byte header."""
    body = bytearray()

    def align(n):
        body.extend(b"\0" * (-len(body) % n))

    name = frame_id.encode() + b"\0"
    body += struct.pack("<iII", stamp_ns // 10**9, stamp_ns % 10**9, len(name)) + name
    align(4)
    body += struct.pack("<III", 128, 128, len(events))
    for x, y, t, pol in events:
        align(4)
        body += struct.pack("<II", x, y)
        align(8)
        body += struct.pack("<q", t) + bytes([pol])
    return b"\x00\x01\x00\x00" + bytes(body)


EVENTS = [(0, 0, 5, 1), (127, 3, 6, 0), (64, 127, 2**40, 1), (1, 2, 7, 0)]


@pytest.mark.parametrize("frame_id", ["event_camera", "cam", "abcd"])
def test_decodes_events_whatever_the_alignment(frame_id):
    stamp, ev = decode_event_array(cdr_event_array(2_002_000_000, frame_id, EVENTS))
    assert stamp == 2_002_000_000
    assert [tuple(int(v) for v in e) for e in ev[["x", "y", "t_ns", "pol"]]] == EVENTS


def test_decodes_an_empty_batch():
    stamp, ev = decode_event_array(cdr_event_array(4 * MS, "event_camera", []))
    assert stamp == 4 * MS and ev.size == 0


def test_rejects_pixel_outside_the_sensor():
    with pytest.raises(ValueError):
        decode_event_array(cdr_event_array(4 * MS, "event_camera", [(128, 0, 1, 1)]))


def test_decoder_matches_rclpy():
    serialization = pytest.importorskip("rclpy.serialization")
    msgs = pytest.importorskip("event_camera_plugin.msg")
    m = msgs.EventArray()
    m.header.stamp.sec, m.header.stamp.nanosec, m.header.frame_id = 3, 14_000_000, "event_camera"
    rng = np.random.default_rng(5)
    for _ in range(257):
        e = msgs.Event()
        e.x, e.y = int(rng.integers(128)), int(rng.integers(128))
        e.t_ns, e.polarity = int(rng.integers(2**40)), bool(rng.integers(2))
        m.events.append(e)
    stamp, ev = decode_event_array(serialization.serialize_message(m))
    assert stamp == 3_014_000_000
    assert [(e.x, e.y, e.t_ns, int(e.polarity)) for e in m.events] == [tuple(int(v) for v in r) for r in ev[["x", "y", "t_ns", "pol"]]]


def test_no_gaps_in_a_complete_stream():
    g = find_gaps(np.arange(0, 21 * MS, 2 * MS), 2 * MS, (0, 20 * MS))
    assert (g.expected, g.received, g.missing, g.duplicate_or_reordered) == (11, 11, 0, 0)


def test_counts_lost_messages_inside_and_at_the_ends():
    stamps = np.array([2, 4, 10, 12, 14]) * MS
    g = find_gaps(stamps, 2 * MS, (0, 18 * MS))
    assert g.missing == 1 + 2 + 2
    assert g.largest_gap_ns == 6 * MS


def test_counts_duplicates_and_reordering():
    stamps = np.array([0, 2, 2, 6, 4, 8]) * MS
    assert find_gaps(stamps, 2 * MS, (0, 8 * MS)).duplicate_or_reordered == 2


def test_t_us_starts_at_offset_and_wraps():
    t = to_t_us(np.array([10 * MS, 11 * MS, 13 * MS]), 10 * MS, 2**32 - 1500)
    assert t.tolist() == [2**32 - 1500, 2**32 - 500, 1500]


def stream_with(event_t_us, heartbeat_t_us):
    ev = np.zeros(len(event_t_us), STREAM_EVENT_DTYPE)
    ev["t_us"] = event_t_us
    empty = np.empty(0, np.uint32)
    return SensorStream(ev, np.asarray(heartbeat_t_us, np.uint32), empty, empty, np.empty((0, 3), np.int16), 0)


def test_event_on_a_heartbeat_belongs_to_that_batch():
    counts = batch_counts(stream_with([1, 2000, 2001, 3999, 4000], [2000, 4000, 6000]))
    assert counts.tolist() == [2, 3, 0]


def test_batches_count_across_the_32_bit_wrap():
    hb = [2**32 - 2000, 0, 2000]
    counts = batch_counts(stream_with([2**32 - 2500, 2**32 - 1, 5, 1999, 2000], hb))
    assert counts.tolist() == [1, 1, 3]


def test_background_noise_is_seeded_and_near_its_rate():
    a = background_events(0, 2 * 10**9, 0.5, seed=7)
    assert np.array_equal(a, background_events(0, 2 * 10**9, 0.5, seed=7))
    assert not np.array_equal(a, background_events(0, 2 * 10**9, 0.5, seed=8))
    expected = 0.5 * 128 * 128 * 2
    assert abs(a.size - expected) < 5 * math.sqrt(expected)
    assert np.all(np.diff(a["t_ns"]) >= 0)


def test_gyro_model_is_seeded_with_a_constant_bias():
    ideal = np.zeros((20000, 3))
    noisy, bias = gyro_model(ideal, seed=3)
    again, _ = gyro_model(ideal, seed=3)
    assert np.array_equal(noisy, again)
    assert np.allclose((noisy - bias).std(axis=0), 0.005, rtol=0.05)
    assert np.allclose(noisy.mean(axis=0), bias, atol=3 * 0.005 / math.sqrt(20000))


def test_yaw_left_is_negative_optical_wy():
    w = body_flu_to_optical(np.array([[0.0, 0.0, 0.5]]))
    assert w.tolist() == [[0.0, -0.5, 0.0]]


def test_nose_down_pitch_is_negative_optical_wx():
    # Nose down is positive rotation about body y (left); the scene moves up in the image.
    w = body_flu_to_optical(np.array([[0.0, 0.3, 0.0]]))
    assert w.tolist() == [[-0.3, 0.0, 0.0]]


def test_q4_12_rounds_and_saturates():
    q = to_q4_12(np.array([1.0, -1.0, 0.00012, 0.00013, 8.0, -9.0]))
    assert q.tolist() == [4096, -4096, 0, 1, 32767, -32768]


def sine_scenario():
    return parse(
        {
            "id": "t", "scene": "S4", "seeds": [1], "duration_s": 15.0,
            "drone": {"speed_mps": 2.0, "altitude_m": 1.5, "start_jitter_m": 0.0},
            "yaw": {"profile": "sine", "amplitude_rad": 0.35, "freq_hz": 0.25},
            "sensor": {"noise_rate_hz_per_px": 0.1}, "world": {"background": "walls"},
        },
        "test",
    )


def test_straight_path_while_turned_left_commands_rightward_body_velocity():
    state = State(0, 5.0, 0.0, 1.5, math.pi / 2)
    c = command(sine_scenario(), state, (0.0, 0.0), run_t_s=0.0)
    assert c.vx_body_mps == pytest.approx(0.0, abs=1e-12)
    assert c.vy_body_mps == pytest.approx(-2.0)


def test_settling_holds_the_start_point_and_altitude():
    state = State(0, 0.2, -0.1, 1.4, 0.0)
    c = command(sine_scenario(), state, (0.0, 0.0), run_t_s=None)
    assert c.vx_body_mps < 0 and c.vy_body_mps > 0 and c.vz_mps > 0 and c.yaw_rate_rps == 0


def straight_flight(x_end_m, obstacle=None):
    t = np.arange(0, 1001) * MS
    x = np.linspace(0.0, x_end_m, t.size)
    pos = np.column_stack([x, np.zeros_like(x), np.full_like(x, 1.5)])
    empty = np.empty(0, np.int64)
    rec = Recording({"run_start_ns": 0, "run_end_ns": int(t[-1])}, empty, empty, np.empty(0), empty,
                    np.empty((0, 3)), t, pos, np.zeros((t.size, 4)), empty, None, {})
    data = {
        "id": "t", "scene": "S1" if obstacle else "S4", "seeds": [1], "duration_s": 15.0,
        "drone": {"speed_mps": 2.0, "altitude_m": 1.5, "start_jitter_m": 0.0},
        "yaw": {"profile": "none"} if obstacle else {"profile": "sine", "amplitude_rad": 0.3, "freq_hz": 0.25},
        "sensor": {"noise_rate_hz_per_px": 0.1}, "world": {"background": "walls"},
    }
    if obstacle:
        data["obstacle"] = [obstacle]
    return rec, parse(data, "test")


def test_contact_when_the_footprint_reaches_a_pole_surface():
    rec, s = straight_flight(20.0, {"shape": "pole", "x_m": 15.0, "y_m": 0.0, "diameter_m": 0.3, "texture": "stripes"})
    t = contact_time_ns(rec, s, 0.356)
    x = 20.0 * t / (1000 * MS)
    assert x == pytest.approx(15.0 - 0.15 - 0.356, abs=0.03)


def test_contact_with_the_far_wall():
    rec, s = straight_flight(WALL_DISTANCE_M)
    assert contact_time_ns(rec, s, 0.356) is not None
    rec, s = straight_flight(WALL_DISTANCE_M - 1.0)
    assert contact_time_ns(rec, s, 0.356) is None


def test_batches_count_a_wrap_with_no_event_before_it():
    hb = [2**32 - 2000, 0, 2000]
    assert batch_counts(stream_with([5, 1999, 2000], hb)).tolist() == [0, 0, 3]


def test_contact_when_the_footprint_reaches_a_box_face():
    rec, s = straight_flight(20.0, {"shape": "box", "x_m": 15.0, "y_m": 0.3, "texture": "stripes"})
    t = contact_time_ns(rec, s, 0.356)
    x = 20.0 * t / (1000 * MS)
    assert x == pytest.approx(15.0 - 0.25 - 0.356, abs=0.03)


def test_sensor_stream_clock_heartbeats_and_lost_batches():
    rec, s = straight_flight(5.0)
    start = 1 * MS
    batch_t = np.array([2, 4, 8]) * MS
    events = np.zeros(3, EVENT_DTYPE)
    events["t_ns"] = [2 * MS, 5 * MS, 8_500_000]
    events["x"], events["y"], events["pol"] = [1, 2, 3], [4, 5, 6], [1, 0, 1]
    rec = rec.__class__(
        {"run_start_ns": start, "run_end_ns": 10 * MS, "seed": 4}, batch_t, np.array([1, 1, 1]), events,
        rec.truth_t_ns, np.zeros((rec.truth_t_ns.size, 3)), rec.truth_t_ns, rec.truth_pos_enu_m,
        rec.truth_quat_wxyz, rec.frame_t_ns, None, {},
    )
    s = parse({**_s4(), "t_offset_us": 2**32 - 3000, "sensor": {"noise_rate_hz_per_px": 0.0}}, "test")
    st = sensor_stream(rec, s)
    rel = [(int(t) - (2**32 - 3000)) % 2**32 for t in st.heartbeat_t_us]
    assert rel == [1000, 3000, 5000, 7000, 9000]
    lost = [(int(t) - (2**32 - 3000)) % 2**32 for t in st.lost_batch_t_us]
    assert lost == [5000, 9000]
    assert [(int(t) - (2**32 - 3000)) % 2**32 for t in st.events["t_us"]] == [1000, 4000, 7500]
    assert st.events["x"].tolist() == [1, 2, 3]
    assert st.gyro_q4_12.shape == (rec.gyro_t_ns[(rec.gyro_t_ns >= start) & (rec.gyro_t_ns <= 10 * MS)].size, 3)


def _s4():
    return {
        "id": "t", "scene": "S4", "seeds": [4], "duration_s": 15.0,
        "drone": {"speed_mps": 2.0, "altitude_m": 1.5, "start_jitter_m": 0.0},
        "yaw": {"profile": "sine", "amplitude_rad": 0.3, "freq_hz": 0.25},
        "sensor": {"noise_rate_hz_per_px": 0.1}, "world": {"background": "walls"},
    }

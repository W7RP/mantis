"""Closed-loop scoring on synthetic runs: lead time, early alarms, false
actions, fault brakes, staying stopped, and the braking table."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from sim.braking import D_BRAKE_M, SPEED_MPS, d_brake_m, required_lead_s
from sim.scenario_config import load
from sim.score_closed_loop import distance_to_contact_m, score
from sim.x3_size import X3_FOOTPRINT_RADIUS_M

REPO = Path(__file__).resolve().parents[2]
S1 = "sim/scenarios/dev/s1_pole30_v20.toml"  # pole 0.3 m at x = 14, y = 0
S3 = "sim/scenarios/dev/s3_pole30_left_v30.toml"
S7 = "sim/scenarios/dev/s7_camera_stop_v20.toml"
STEP_S = 0.002
START_NS = 2_000_000_000


def write_run(tmp: Path, config: str, x: np.ndarray, action: np.ndarray, fault_at: int | None = None,
              cam_stop_s: float | None = None, scenario_s: float | None = None,
              events: np.ndarray | None = None, alarm: np.ndarray | None = None) -> Path:
    n = x.size
    t_ns = START_NS + (np.arange(n) + 1) * 2_000_000
    cam = np.zeros(n, bool)
    if fault_at is not None:
        cam[fault_at:] = True
    zeros = np.zeros(n, np.int64)
    # Events while moving, none once braked; alarms never set unless a test does.
    events = np.where(action == 0, 100, 0) if events is None else events
    np.savez(tmp / "run.npz", t_ns=t_ns, x_m=x, y_m=np.zeros(n), z_m=np.full(n, 1.5), yaw_rad=np.zeros(n),
             action=action, cam_timeout=cam, gyro_timeout=np.zeros(n, bool), cmd_latency_cycles=np.full(n, -1),
             plugin_events=events, alarm=np.zeros(n, bool) if alarm is None else alarm,
             gyro_samples=np.full(n, 2), batch_lost=np.zeros(n, bool), dropped=zeros)
    end = int(t_ns[-1])
    meta = {"config": config, "detector": "rtl", "run_start_ns": START_NS, "run_end_ns": end,
            "scenario_end_ns": START_NS + round((scenario_s or n * STEP_S) * 1e9),
            "cam_stop_ns": -1 if cam_stop_s is None else START_NS + round(cam_stop_s * 1e9),
            "gyro_stop_ns": -1, "wall_s": 0.0}
    (tmp / "meta.json").write_text(json.dumps(meta))
    return tmp


def cruise_then_stop(v: float, brake_step: int, n: int, stop_after: int) -> tuple[np.ndarray, np.ndarray]:
    """x for constant speed v until brake_step, a linear slow-down over stop_after steps, then still."""
    speed = np.full(n, v)
    ramp = np.linspace(v, 0.0, stop_after)
    speed[brake_step:brake_step + stop_after] = ramp
    speed[brake_step + stop_after:] = 0.0
    x = np.cumsum(speed * STEP_S)
    action = np.zeros(n, np.int64)
    action[brake_step:] = 1
    return x, action


def test_distance_to_contact_uses_the_footprint():
    s = load(REPO / S1)
    d = distance_to_contact_m(s, np.array([0.0, 0.0]), np.array([1.0, 0.0]))
    assert d == pytest.approx(14.0 - 0.15 - X3_FOOTPRINT_RADIUS_M, abs=0.003)
    assert distance_to_contact_m(s, np.array([0.0, 2.0]), np.array([1.0, 0.0])) is None


def test_lead_time_hit_and_stay_stopped(tmp_path):
    x, action = cruise_then_stop(2.0, brake_step=2500, n=5000, stop_after=800)
    r = score(write_run(tmp_path, S1, x, action))
    contact_x = 14.0 - 0.15 - X3_FOOTPRINT_RADIUS_M
    assert r.lead_s == pytest.approx((contact_x - x[2500]) / 2.0, abs=0.01)
    assert r.required_s == pytest.approx(required_lead_s(2.0))
    assert r.hit and r.false_actions == 0 and not r.collision
    assert r.faded and r.stayed_stopped and r.moved_after_stop_m < 0.01
    assert r.stop_clearance_m == pytest.approx(r.stop_distance_m - X3_FOOTPRINT_RADIUS_M)


def test_alarm_more_than_three_seconds_out_is_an_early_false_action(tmp_path):
    x, action = cruise_then_stop(2.0, brake_step=400, n=5000, stop_after=800)
    r = score(write_run(tmp_path, S1, x, action))
    assert r.lead_s > 3.0 and not r.hit and r.false_actions == 1


def test_no_alarm_on_a_collision_course_is_a_miss_and_a_collision(tmp_path):
    x = np.cumsum(np.full(5000, 2.0 * STEP_S))
    r = score(write_run(tmp_path, S1, x, np.zeros(5000, np.int64)))
    assert r.hit is False and r.collision and r.lead_s is None


def test_resuming_cruise_fails_stayed_stopped(tmp_path):
    x, action = cruise_then_stop(2.0, brake_step=2500, n=5000, stop_after=800)
    action[4500:] = 0
    x[4500:] += np.cumsum(np.full(500, 1.0 * STEP_S))
    r = score(write_run(tmp_path, S1, x, action))
    assert r.stayed_stopped is False


def test_false_actions_on_a_near_miss_and_only_inside_the_scenario(tmp_path):
    n = 4000
    x = np.cumsum(np.full(n, 2.0 * STEP_S))
    action = np.zeros(n, np.int64)
    action[1000:1500] = 1   # one onset at 2 s (a false action)
    action[3500:] = 1       # one in the hold after the scenario's 6 s: not judged
    r = score(write_run(tmp_path, S3, x, action, scenario_s=6.0))
    assert r.false_actions == 1
    # Only cruising counts as flight that could make a false action: 6 s less the 1 s braked.
    assert r.scored_min == pytest.approx(5.0 / 60)


def test_stop_held_by_a_persisting_alarm_does_not_count_as_faded(tmp_path):
    x, action = cruise_then_stop(2.0, brake_step=2500, n=5000, stop_after=800)
    alarm = action.astype(bool)
    r = score(write_run(tmp_path, S1, x, action, alarm=alarm))
    assert r.faded is False and r.stayed_stopped is False
    events = np.full(5000, 100)
    r = score(write_run(tmp_path, S1, x, action, events=events))
    assert r.faded is False and r.stayed_stopped is False


def test_a_drone_that_never_flew_is_invalid(tmp_path):
    r = score(write_run(tmp_path, S3, np.zeros(3000), np.zeros(3000, np.int64)))
    assert r.flew is False
    x = np.cumsum(np.full(3000, 2.0 * STEP_S))
    assert score(write_run(tmp_path, S3, x, np.zeros(3000, np.int64))).flew is True


def test_brake_before_speed_is_known_is_unscored_not_a_crash(tmp_path):
    x, action = cruise_then_stop(2.0, brake_step=3, n=3000, stop_after=800)
    r = score(write_run(tmp_path, S1, x, action))
    assert r.hit is False and r.lead_s is None


def test_fault_brake_is_not_a_false_action(tmp_path):
    n = 4000
    x, action = cruise_then_stop(2.0, brake_step=2005, n=n, stop_after=800)
    r = score(write_run(tmp_path, S7, x, action, fault_at=2005, cam_stop_s=4.0))
    assert r.fault_brake and r.false_actions == 0
    assert r.fault_to_brake_s == pytest.approx(0.012, abs=0.0021)


def test_braking_table_interpolates_and_errs_long_outside():
    assert d_brake_m(SPEED_MPS[2]) == pytest.approx(D_BRAKE_M[2])
    mid = (SPEED_MPS[0] + SPEED_MPS[1]) / 2
    assert d_brake_m(mid) == pytest.approx((D_BRAKE_M[0] + D_BRAKE_M[1]) / 2)
    # Outside the table the estimate is at least what the trend through the
    # nearest two rows would give.
    lo_slope = (D_BRAKE_M[1] - D_BRAKE_M[0]) / (SPEED_MPS[1] - SPEED_MPS[0])
    assert d_brake_m(1.0) >= D_BRAKE_M[0] - lo_slope * (SPEED_MPS[0] - 1.0)
    hi_slope = (D_BRAKE_M[-1] - D_BRAKE_M[-2]) / (SPEED_MPS[-1] - SPEED_MPS[-2])
    assert d_brake_m(4.2) >= D_BRAKE_M[-1] + hi_slope * (4.2 - SPEED_MPS[-1])

import copy
from pathlib import Path

import pytest

from sim.scenario_config import ConfigError, check, load, load_dir, parse

DEV_DIR = Path(__file__).resolve().parents[1] / "scenarios" / "dev"

S2_BASE = {
    "id": "s2_test",
    "scene": "S2",
    "seeds": [1, 2],
    "duration_s": 10.0,
    "drone": {"speed_mps": 2.0, "altitude_m": 1.5, "start_jitter_m": 0.05},
    "yaw": {"profile": "none"},
    "sensor": {"noise_rate_hz_per_px": 0.1},
    "world": {"background": "walls"},
    "expect": {"dodge_side": "right"},
    "obstacle": [{"shape": "box", "x_m": 14.0, "y_m": 0.4, "texture": "stripes"}],
}


def scenario(**changes):
    data = copy.deepcopy(S2_BASE)
    for key, value in changes.items():
        data[key] = value
    return parse(data, "test")


def with_obstacle(**fields):
    obstacle = dict(S2_BASE["obstacle"][0], **fields)
    return scenario(obstacle=[obstacle])


def test_base_s2_config_is_valid():
    s = scenario()
    assert check(s) == []
    assert s.expected() == "dodge_right"


def test_box_clearance_uses_its_half_width():
    assert with_obstacle(y_m=0.4).obstacles[0].clearance_m() == pytest.approx(-0.1)
    assert with_obstacle(y_m=-1.6).obstacles[0].clearance_m() == pytest.approx(1.1)


def test_pole_clearance_uses_its_radius():
    s = with_obstacle(shape="pole", diameter_m=0.3, y_m=1.3)
    assert s.obstacles[0].clearance_m() == pytest.approx(1.15)


def test_dodge_side_must_be_the_clearer_side():
    s = scenario(expect={"dodge_side": "left"})
    assert any("dodge_side should be right" in e for e in check(s))


def s3_with_box_at(y_m):
    data = copy.deepcopy(S2_BASE)
    data["scene"] = "S3"
    del data["expect"]
    data["obstacle"][0]["y_m"] = y_m
    return parse(data, "test")


def test_rejects_clearance_in_the_unused_band():
    errors = check(s3_with_box_at(1.2))
    assert any("unused band" in e for e in errors)


def test_near_miss_is_not_a_collision_course():
    s = s3_with_box_at(-1.6)
    assert check(s) == []
    assert s.expected() == "no_action"


def test_rejects_run_too_short_to_reach_the_obstacle():
    errors = check(scenario(duration_s=5.0))
    assert any("shorter than" in e for e in errors)


def test_rejects_speed_outside_the_spec_range():
    errors = check(scenario(drone={"speed_mps": 5.0, "altitude_m": 1.5, "start_jitter_m": 0.0}))
    assert any("speed" in e for e in errors)


def test_fault_outside_s7_is_rejected():
    errors = check(scenario(fault={"source": "camera", "at_s": 2.0}))
    assert any("fault belongs in S7" in e for e in errors)


def test_boolean_is_not_accepted_as_a_number():
    with pytest.raises(ConfigError):
        scenario(duration_s=True)


def test_unknown_scene_is_rejected():
    with pytest.raises(ConfigError):
        scenario(scene="S9")


def test_id_must_match_file_name(tmp_path):
    src = (DEV_DIR / "s1_pole30_v20.toml").read_text()
    path = tmp_path / "renamed.toml"
    path.write_text(src)
    with pytest.raises(ConfigError):
        load(path)


def test_every_dev_config_is_valid():
    assert load_dir(DEV_DIR)


def test_dev_set_has_enough_runs_to_judge_r1_r2_r7():
    scenarios = load_dir(DEV_DIR)
    runs = {scene: 0 for scene in ("S1", "S3", "S4", "S5", "S7")}
    seconds_no_collision = 0.0
    for s in scenarios:
        if s.scene in runs:
            runs[s.scene] += len(s.seeds)
        if s.scene in ("S3", "S4"):
            seconds_no_collision += s.duration_s * len(s.seeds)
    assert runs["S1"] >= 20
    assert runs["S5"] >= 20
    assert seconds_no_collision >= 6 * 60
    assert runs["S7"] > 0


def test_dev_set_covers_every_scene_and_both_dodge_sides():
    scenarios = load_dir(DEV_DIR)
    assert {s.scene for s in scenarios} == {"S1", "S2", "S3", "S4", "S5", "S6", "S7"}
    assert {s.dodge_side for s in scenarios if s.scene == "S2"} == {"left", "right"}


def test_dev_set_includes_a_timestamp_wrap_inside_a_run():
    us_per_s = 1_000_000
    assert any(
        s.t_offset_us + s.duration_s * us_per_s >= 2**32 for s in load_dir(DEV_DIR)
    )


def test_start_jitter_cannot_push_a_near_miss_into_the_unused_band():
    jittery = {"speed_mps": 2.0, "altitude_m": 1.5, "start_jitter_m": 0.25}
    data = copy.deepcopy(S2_BASE)
    data["scene"] = "S3"
    del data["expect"]
    data["drone"] = jittery
    data["obstacle"][0]["y_m"] = -1.6
    errors = check(parse(data, "test"))
    assert any("unused band" in e for e in errors)


def test_start_jitter_cannot_push_a_collision_out_of_its_class():
    errors = check(scenario(drone={"speed_mps": 2.0, "altitude_m": 1.5, "start_jitter_m": 0.65}))
    assert any("unused band" in e for e in errors)


S4_SINE = {
    "id": "s4_test",
    "scene": "S4",
    "seeds": [1],
    "duration_s": 15.0,
    "drone": {"speed_mps": 2.0, "altitude_m": 1.5, "start_jitter_m": 0.05},
    "yaw": {"profile": "sine", "amplitude_rad": 0.35, "freq_hz": 0.25},
    "sensor": {"noise_rate_hz_per_px": 0.1},
    "world": {"background": "walls"},
}


def test_rejects_a_sine_yaw_faster_than_the_x3_can_fly():
    data = copy.deepcopy(S4_SINE)
    assert check(parse(data, "test")) == []
    data["yaw"]["freq_hz"] = 0.5
    errors = check(parse(data, "test"))
    assert any("yaw acceleration" in e for e in errors)


def cal(**changes):
    data = copy.deepcopy(S4_SINE)
    data.update(scene="CAL", duration_s=8.0)
    data["drone"] = {"speed_mps": 0.0, "altitude_m": 1.5, "start_jitter_m": 0.0}
    data.update(changes)
    return parse(data, "test")


def test_cal_hovers_and_rotates():
    assert check(cal()) == []
    assert any("speed must be 0" in e for e in check(cal(drone={"speed_mps": 1.5, "altitude_m": 1.5, "start_jitter_m": 0.0})))
    assert any("CAL rotates in place" in e for e in check(cal(yaw={"profile": "none"})))


def test_cal_may_not_have_an_obstacle():
    obstacle = {"shape": "pole", "x_m": 14.0, "y_m": 2.0, "diameter_m": 0.3, "texture": "stripes"}
    assert any("CAL rotates in place" in e for e in check(cal(obstacle=[obstacle])))


def test_every_calib_config_is_valid():
    assert {s.scene for s in load_dir(DEV_DIR.parent / "calib")} == {"CAL"}


def test_rejects_a_run_that_ends_near_a_wall():
    data = copy.deepcopy(S4_SINE)
    data["drone"]["speed_mps"] = 4.0
    data["duration_s"] = 12.0
    assert check(parse(data, "test")) == []
    data["duration_s"] = 15.0
    errors = check(parse(data, "test"))
    assert any("of the walls" in e for e in errors)

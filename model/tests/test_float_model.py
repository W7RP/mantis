import json

import numpy as np
import pytest

from model.dataset import load_dev
from model.float_model import SIDE_LEFT, SIDE_RIGHT, FrontEnd, Roi, TtcParams, event_ttc_s, features, ttc_surface
from model.neighbours import NONE, PriorLookup
from model.tests.synthetic import QUIET, looming_square, make_inputs


def test_prior_lookup_matches_a_sequential_map():
    rng = np.random.default_rng(7)
    x = rng.integers(0, 4, 400)
    y = rng.integers(0, 4, 400)
    lookup = PriorLookup(x, y)
    for dx, dy in ((0, 0), (1, 0), (-1, 1), (0, -1)):
        got = lookup.at_offset(dx, dy)
        last = {}
        for i in range(x.size):
            q = (x[i] + dx, y[i] + dy)
            on = 0 <= q[0] < 128 and 0 <= q[1] < 128
            assert got[i] == (last.get(q, NONE) if on else NONE)
            last[(x[i], y[i])] = i


def test_prior_lookup_never_reads_off_the_sensor():
    lookup = PriorLookup(np.array([0, 127, 0]), np.array([0, 127, 0]))
    assert (lookup.at_offset(-1, 0) == NONE).all()
    assert (lookup.at_offset(1, 1)[1] == NONE)


def test_noise_filter_keeps_events_with_a_recent_neighbour_only():
    inp = make_inputs([0, 1000, 20000, 40000], [10, 11, 50, 51], [10, 10, 50, 50], duration_us=60000)
    f = features(inp, QUIET)
    # The second event has a neighbour 1 ms earlier; the fourth one 20 ms earlier.
    assert list(zip(f.x, f.y)) == [(11, 10)]


@pytest.mark.parametrize("tau_s", [0.5, 1.0, 2.0])
def test_event_ttc_recovers_the_time_to_contact_of_an_expanding_square(tau_s):
    t, x, y = looming_square(tau_s=tau_s)
    f = features(make_inputs(t, x, y), QUIET)
    tau = event_ttc_s(f, age_max_us=500_000)
    far = np.hypot(f.x - 63.5, f.y - 63.5) >= 12
    seen = tau[far & (tau > 0)]
    assert seen.size > 100
    assert np.median(seen) == pytest.approx(tau_s, rel=0.15)


def test_ttc_detector_alarms_on_approach_and_not_on_a_sideways_sweep():
    p = TtcParams(Roi(8, 128), age_max_us=250_000, tau_min_s=0.1, tau_max_s=1.5, window_ticks=10, count_threshold=10)
    t, x, y = looming_square(tau_s=1.0)
    assert ttc_surface(features(make_inputs(t, x, y), QUIET), p).alarm.any()
    # A vertical edge crossing the whole image at 100 px/s: flow is not radial.
    sweep_t = np.repeat(np.arange(128) * 10_000, 128)
    sweep_x = np.repeat(np.arange(128), 128)
    sweep_y = np.tile(np.arange(128), 128)
    assert not ttc_surface(features(make_inputs(sweep_t, sweep_x, sweep_y), QUIET), p).alarm.any()


def test_rotation_gate_blocks_the_alarm():
    p = TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10)
    t, x, y = looming_square(tau_s=1.0)
    gated = FrontEnd(5000, gate_radps=0.1, gate_hold_ticks=0)
    f = features(make_inputs(t, x, y, gyro_radps=0.2), gated)
    assert f.gate.all()
    assert not ttc_surface(f, p).alarm.any()


def test_side_points_away_from_the_busier_half():
    from model.float_model import _side

    assert list(_side(np.array([5, 1, 2]), np.array([1, 5, 2]))) == [SIDE_RIGHT, SIDE_LEFT, 0]


def test_load_dev_refuses_a_recording_outside_the_dev_set(tmp_path):
    (tmp_path / "meta.json").write_text(json.dumps({"config": "sim/scenarios/held-out/s1_pole20_v40.toml"}))
    with pytest.raises(ValueError, match="not a dev config"):
        load_dev(tmp_path)


def test_window_sum_covers_the_current_tick_and_the_ones_before():
    from model.float_model import window_sum

    assert list(window_sum(np.array([1, 2, 3, 4, 5]), 3)) == [1, 3, 6, 9, 12]
    assert list(window_sum(np.array([7, 0, 0]), 1)) == [7, 0, 0]


def test_gate_hold_extends_each_fast_tick():
    from model.float_model import _hold

    flags = np.zeros(10, bool)
    flags[[2, 3]] = True
    assert list(np.flatnonzero(_hold(flags, 2))) == [2, 3, 4, 5]
    assert list(np.flatnonzero(_hold(flags, 0))) == [2, 3]

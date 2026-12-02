import numpy as np

from model.fixed import map_age, map_time
from model.fixed_model import FixedConfig
from model.fixed_model import run as run_fixed
from model.float_model import Roi, TtcParams, features, ttc_surface
from model.tests.synthetic import QUIET, looming_square, make_inputs


def test_map_age_wraps_with_the_16_bit_map():
    assert map_age(map_time(2**32 - 32), map_time(2**32 - 64)) == 1
    assert map_age(map_time(31), map_time(2**32 - 32)) == 1
    assert map_age(map_time(2**21), map_time(0)) == 0


def test_fixed_model_is_unchanged_across_the_32_bit_wrap():
    t, x, y = looming_square(tau_s=1.0)
    c = FixedConfig.from_float(QUIET, TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10))
    plain, plain_trace = run_fixed(make_inputs(t, x, y, t0_us=0), c)
    # Starting 0.3 s before the wrap puts it in the middle of the approach.
    wrapped, wrapped_trace = run_fixed(make_inputs(t, x, y, t0_us=2**32 - 300_000), c)
    assert plain.alarm.any()
    np.testing.assert_array_equal(plain.alarm, wrapped.alarm)
    np.testing.assert_array_equal(plain_trace.tau, wrapped_trace.tau)


def test_fixed_filter_ignores_unwritten_and_aliased_map_entries():
    c = FixedConfig.from_float(QUIET, TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10))
    # Event 0 has no written neighbour; event 2 comes exactly one 16-bit map period after
    # event 1 at the next pixel, so a map without valid bits would see age 0.
    t = [100, 1000, 1000 + 2**21]
    _, trace = run_fixed(make_inputs(t, [5, 40, 41], [5, 40, 40]), c)
    assert not trace.keep.any()


def test_fixed_model_follows_the_float_model_on_a_clean_approach():
    p = TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10)
    t, x, y = looming_square(tau_s=1.0)
    inp = make_inputs(t, x, y)
    float_alarm = ttc_surface(features(inp, QUIET), p).alarm
    fixed_alarm = run_fixed(inp, FixedConfig.from_float(QUIET, p))[0].alarm
    first = lambda a: int(np.flatnonzero(a)[0])  # noqa: E731
    assert abs(first(float_alarm) - first(fixed_alarm)) <= 2


def test_config_refuses_a_window_the_rtl_would_clamp():
    import pytest

    base = FixedConfig.from_float(QUIET, TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10))
    from dataclasses import replace

    for bad in (0, 33):
        with pytest.raises(ValueError):
            replace(base, window_ticks=bad)


def test_event_stamped_at_a_heartbeat_counts_in_the_tick_it_closes():
    c = FixedConfig.from_float(QUIET, TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10))
    _, trace = run_fixed(make_inputs([1000, 2000, 2001], [40, 41, 42], [40, 40, 40], duration_us=6000), c)
    assert list(trace.keep) == [False, True, True]
    assert list(trace.tick) == [0, 1]


def test_gyro_sample_at_a_heartbeat_gates_the_tick_it_closes():
    from dataclasses import replace

    c = FixedConfig.from_float(QUIET, TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10))
    inp = make_inputs([100], [5], [5], duration_us=10_000)
    gyro = inp.gyro_q4_12.copy()
    on_hb = int(np.flatnonzero(inp.gyro_t_us == 4000)[0])
    gyro[on_hb, 2] = -(c.gate_q4_12 + 1)
    _, trace = run_fixed(replace(inp, gyro_q4_12=gyro), c)
    assert list(trace.gate) == [False, True, False, False, False]


def test_fixed_filter_treats_a_swept_entry_as_invalid():
    from model.fixed import MAP_UNIT_US, STALE_UNITS

    c = FixedConfig.from_float(QUIET, TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10))
    # The neighbour is 1.5 x STALE_UNITS old: still unambiguous in 16 bits, but swept.
    late = 1000 + int(1.5 * STALE_UNITS) * MAP_UNIT_US
    _, trace = run_fixed(make_inputs([1000, late, late + 100], [40, 41, 42], [40, 40, 40]), c)
    assert list(trace.keep) == [False, False, True]


def test_axis_term_near_the_centre_adds_nothing_with_a_lever_minimum():
    # An edge sweeping right along row 64 at 1 ms per pixel. Kept events are x = 58 to 62;
    # x = 60 is 3.5 px from the centre column (63.5) and x = 61 is 2.5 px.
    t, x = [1000, 2000, 3000, 4000, 5000, 6000], [57, 58, 59, 60, 61, 62]
    inp = make_inputs(t, x, [64] * 6, duration_us=8000)
    p = TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10)
    off = run_fixed(inp, FixedConfig.from_float(QUIET, p))[1].tau
    on_cfg = FixedConfig.from_float(QUIET, TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10, lever_min_px=3.5))
    on = run_fixed(inp, on_cfg)[1].tau
    assert on_cfg.lever_min == 7
    assert off[2] != 0 and off[3] != 0
    assert on[2] == off[2]
    assert on[3] == 0 and on[4] == 0


def test_fixed_model_follows_the_float_model_with_a_lever_minimum():
    p = TtcParams(Roi(8, 128), 250_000, 0.1, 1.5, 10, 10, lever_min_px=3.5)
    t, x, y = looming_square(tau_s=1.0)
    inp = make_inputs(t, x, y)
    float_alarm = ttc_surface(features(inp, QUIET), p).alarm
    fixed_alarm = run_fixed(inp, FixedConfig.from_float(QUIET, p))[0].alarm
    first = lambda a: int(np.flatnonzero(a)[0])  # noqa: E731
    assert abs(first(float_alarm) - first(fixed_alarm)) <= 2

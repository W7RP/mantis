import numpy as np
import pytest

from model.dataset import Truth
from model.float_model import SIDE_RIGHT, Decisions
from model.score import EARLY_WINDOW_S, required_lead_s, score_run
from model.tests.synthetic import TICK_US


def _truth(contact_s=None, fault_s=None, dodge=None, speed=2.0, end_s=10.0):
    us = lambda s: None if s is None else int(s * 1e6)  # noqa: E731
    return Truth("S1", "x", speed, us(contact_s), us(contact_s or end_s), us(fault_s), dodge)


def _decisions(alarm_ticks, n=5000, side=SIDE_RIGHT):
    alarm = np.zeros(n, bool)
    alarm[list(alarm_ticks)] = True
    return Decisions(alarm=alarm, side=np.full(n, side, np.int8)), np.arange(1, n + 1) * TICK_US


def test_score_counts_lead_time_from_the_first_alarm_in_the_window():
    d, hb = _decisions(range(3000, 3200))
    s = score_run(d, hb, _truth(contact_s=8.0, dodge="right"))
    assert s.lead_s == pytest.approx(8.0 - 3001 * 2e-3)
    assert s.hit and s.side_ok and s.false_actions == 0
    assert s.required_s == pytest.approx(required_lead_s(2.0)) == pytest.approx(0.8)


def test_score_an_alarm_before_the_window_is_a_false_action_and_not_a_hit():
    early = int((8.0 - EARLY_WINDOW_S - 0.5) / 2e-3)
    d, hb = _decisions([early, *range(3000, 3200)])
    s = score_run(d, hb, _truth(contact_s=8.0))
    assert s.false_actions == 1 and not s.hit


def test_score_a_late_alarm_is_not_a_hit():
    d, hb = _decisions(range(3800, 3900))
    s = score_run(d, hb, _truth(contact_s=8.0))
    assert s.lead_s < s.required_s and not s.hit


def test_score_counts_false_actions_until_the_fault_only():
    d, hb = _decisions([100, 101, 500, 3000])
    s = score_run(d, hb, _truth(fault_s=4.0, end_s=8.0))
    assert s.false_actions == 2
    assert s.scored_min == pytest.approx(4.0 / 60)

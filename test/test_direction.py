"""Unit tests for forward/backward direction selection."""

from look_ahead_control.direction import choose_backward


def test_disabled_always_forward():
    assert not choose_backward(170.0, -10.0, False, False, 15.0)
    assert not choose_backward(170.0, -10.0, True, False, 15.0)


def test_target_behind_switches_to_backward():
    assert choose_backward(170.0, -10.0, False, True, 15.0)


def test_target_ahead_stays_forward():
    assert not choose_backward(-10.0, 170.0, False, True, 15.0)


def test_hysteresis_keeps_forward_near_side():
    # |front| = 95, |rear| = 85: rear is better by only 10 < 15
    assert not choose_backward(95.0, -85.0, False, True, 15.0)
    # |front| = 100, |rear| = 80: rear is better by 20 > 15
    assert choose_backward(100.0, -80.0, False, True, 15.0)


def test_hysteresis_keeps_backward_near_side():
    assert choose_backward(85.0, -95.0, True, True, 15.0)
    assert not choose_backward(80.0, -100.0, True, True, 15.0)


def test_zero_hysteresis_picks_smaller_error():
    assert choose_backward(91.0, -89.0, False, True, 0.0)
    assert not choose_backward(89.0, -91.0, True, True, 0.0)


def test_negative_hysteresis_is_treated_as_zero():
    assert not choose_backward(89.0, -91.0, False, True, -30.0)

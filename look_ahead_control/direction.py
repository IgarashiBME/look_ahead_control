"""Forward/backward driving direction selection for look-ahead control."""


def choose_backward(front_deg, rear_deg, backward, allow_backward,
                    hysteresis_deg):
    """
    Return whether to drive backward in this control cycle.

    front_deg and rear_deg are the heading errors of the vehicle's front and
    rear towards the look-ahead target (degrees). The direction whose error
    is smaller is preferred, but the current direction is kept until the
    other one is better by more than hysteresis_deg, so the vehicle does not
    switch every cycle while the target is near its side (about 90 degrees).
    """
    if not allow_backward:
        return False
    margin = max(0.0, hysteresis_deg)
    if backward:
        return not abs(front_deg) + margin < abs(rear_deg)
    return abs(rear_deg) + margin < abs(front_deg)

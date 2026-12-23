import math

import pytest

from g1_xr_teleop.gripper_control import GripperControl, requested_openings


def test_independent_gates_and_direct_resume():
    sample = [1.0, 0.0, 0.8, 1.0, 0.0, False]
    assert requested_openings(sample, 1.01, .25, .2) == (1.0, None)
    assert requested_openings(sample, 1.30, .25, .2) == (None, None)
    sample[:5] = [1.31, .5, .8, 1.0, .8]
    assert requested_openings(sample, 1.32, .25, .2) == (.5, 0.0)
    sample[1] = math.nan
    assert requested_openings(sample, 1.32, .25, .2) == (None, 0.0)
    sample[-1] = True
    assert requested_openings(sample, 1.32, .25, .2) == (None, None)


def test_hold_keeps_closing_preload_and_resumes_without_alignment():
    c = GripperControl()
    assert c.step(0, 1) is None
    c.feedback(2.0, 1)
    c.step(1, 0)
    closing = c.step(1.05, 0)
    assert closing == pytest.approx(1.955)
    for t in [1.1, 1.2, 2.0]:
        c.feedback(1.99, t)
        assert c.step(t, None) == closing
    assert c.step(2.05, 1) == pytest.approx(closing + .045)
    assert c.step(2.5, 1) is None
    c.feedback(3.0, 2.51)
    assert c.step(2.51, None) == 3.0


def test_contact_bounds_and_full_open_without_arrival_gate():
    c = GripperControl()
    for i in range(120):
        t = i * .05
        c.feedback(5.32, t)
        c.step(t, 1)
    assert c.command == 5.40
    assert c.step(t + .05, 0) < 5.40
    for i in range(30):
        t += .05
        c.feedback(5.32, t)
        c.step(t, 0)
    assert c.command == pytest.approx(5.32 - .18)

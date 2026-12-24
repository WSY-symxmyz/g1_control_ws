import math

import numpy as np

from g1_xr_teleop.calibration import CalibrationState


def pose(position=(0.0, 0.0, 0.0), yaw=0.0):
    result = np.eye(4)
    c = math.cos(yaw)
    s = math.sin(yaw)
    result[:3, :3] = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    result[:3, 3] = position
    return result


def test_absolute_gates_left_and_right_independently():
    state = CalibrationState("absolute")
    left = pose((0.3, 0.2, 0.1), yaw=0.2)
    right = pose((0.3, -0.2, 0.1), yaw=-0.2)

    output_left, output_right, transitions = state.update(
        left, right, None, None, True, False, True, True
    )

    assert np.allclose(output_left, left)
    assert output_right is None
    assert transitions == {"left": True, "right": False}
    assert state.snapshot()["left"]["state"] == "absolute_tracking"
    assert state.snapshot()["right"]["state"] == "disarmed"

    output_left, output_right, transitions = state.update(
        left, right, None, None, True, True, True, True
    )
    assert np.allclose(output_left, left)
    assert np.allclose(output_right, right)
    assert transitions == {"left": False, "right": True}


def test_relative_captures_each_robot_pose_without_initial_jump():
    state = CalibrationState("relative")
    left_xr = pose((0.4, 0.25, 0.2), yaw=0.3)
    right_xr = pose((0.4, -0.25, 0.2), yaw=-0.3)
    left_robot = pose((0.25, 0.18, 0.15), yaw=0.1)
    right_robot = pose((0.25, -0.18, 0.15), yaw=-0.1)

    output_left, output_right, transitions = state.update(
        left_xr,
        right_xr,
        left_robot,
        right_robot,
        True,
        False,
        True,
        True,
    )

    assert np.allclose(output_left, left_robot)
    assert output_right is None
    assert transitions == {"left": True, "right": False}
    assert state.snapshot()["left"]["capture_count"] == 1
    assert state.snapshot()["right"]["capture_count"] == 0


def test_relative_applies_translation_and_rotation_deltas():
    state = CalibrationState(
        "relative", position_scale=0.5, rotation_scale=0.5
    )
    xr_anchor = pose((0.4, 0.2, 0.1), yaw=0.2)
    robot_anchor = pose((0.3, 0.1, 0.2), yaw=-0.1)
    state.update(
        xr_anchor,
        xr_anchor,
        robot_anchor,
        robot_anchor,
        True,
        False,
        True,
        True,
    )

    moved_xr = pose((0.6, 0.1, 0.3), yaw=0.6)
    left, right, transitions = state.update(
        moved_xr,
        moved_xr,
        robot_anchor,
        robot_anchor,
        True,
        False,
        True,
        True,
    )

    assert right is None
    assert transitions == {"left": False, "right": False}
    assert np.allclose(left[:3, 3], [0.4, 0.05, 0.3])
    assert np.allclose(left[:3, :3], pose(yaw=0.1)[:3, :3], atol=1e-7)


def test_releasing_one_side_does_not_reset_the_other_side():
    state = CalibrationState("relative")
    identity = pose()
    state.update(
        identity, identity, identity, identity, True, True, True, True
    )

    left, right, transitions = state.update(
        identity, identity, identity, identity, False, True, True, True
    )

    assert left is None
    assert np.allclose(right, identity)
    assert transitions == {"left": False, "right": False}
    snapshot = state.snapshot()
    assert not snapshot["left"]["calibrated"]
    assert snapshot["right"]["calibrated"]


def test_released_side_recaptures_without_affecting_other_capture_count():
    state = CalibrationState("relative")
    identity = pose()
    state.update(
        identity, identity, identity, identity, True, True, True, True
    )
    state.update(
        identity, identity, identity, identity, False, True, True, True
    )

    left, right, transitions = state.update(
        identity, identity, identity, identity, True, True, True, True
    )

    assert np.allclose(left, identity)
    assert np.allclose(right, identity)
    assert transitions == {"left": True, "right": False}
    snapshot = state.snapshot()
    assert snapshot["left"]["capture_count"] == 2
    assert snapshot["right"]["capture_count"] == 1


def test_unhealthy_stream_disarms_both_sides():
    state = CalibrationState("relative")
    identity = pose()
    state.update(
        identity, identity, identity, identity, True, True, True, True
    )

    left, right, transitions = state.update(
        identity, identity, identity, identity, True, True, True, False
    )

    assert left is None and right is None
    assert transitions == {"left": False, "right": False}
    snapshot = state.snapshot()
    assert not snapshot["left"]["calibrated"]
    assert not snapshot["right"]["calibrated"]
    assert snapshot["left"]["last_event"] == "xr_stream_unhealthy"


def test_invalid_left_pose_does_not_interrupt_valid_right_side():
    state = CalibrationState("absolute")
    identity = pose()

    left, right, transitions = state.update(
        None, identity, None, None, True, True, True, True
    )

    assert left is None
    assert np.allclose(right, identity)
    assert transitions == {"left": False, "right": True}
    snapshot = state.snapshot()
    assert snapshot["left"]["state"] == "disarmed"
    assert snapshot["right"]["state"] == "absolute_tracking"


TAKEOVER = dict(max_distance_m=.3, speed_mps=.25, turn_rps=1., min_sec=.6)


def test_takeover_starts_at_robot_and_converges():
    state = CalibrationState("absolute", takeover=TAKEOVER)
    robot, live = pose((.3, .1, .1)), pose((.4, .2, .1), yaw=.8)
    steps, last = [], robot
    for i in range(80):
        out, _, changed = state.update(live, live, robot, robot, True, False, True, now=i / 60)
        assert changed["left"] == (i == 0)
        steps.append(np.linalg.norm(out[:3, 3] - last[:3, 3]))
        last = out
    assert steps[0] < 1e-9 and max(steps) < .25 * 1.6 / 60
    assert np.allclose(out, live)


def test_takeover_refuses_far_hand_until_release():
    state = CalibrationState("absolute", takeover=TAKEOVER)
    robot, far, near = pose((.3, .1, .1)), pose((.7, .1, .1)), pose((.35, .1, .1))
    assert state.update(far, far, robot, robot, True, False, True, now=0.)[0] is None
    assert "back" in state.message
    # Moving close while still gripping does not engage.
    assert state.update(near, near, robot, robot, True, False, True, now=.1)[0] is None
    state.update(near, near, robot, robot, False, False, True, now=.2)
    out, _, changed = state.update(near, near, robot, robot, True, False, True, now=.3)
    assert changed["left"] and np.allclose(out, robot)


def test_far_takeover_is_slow_and_bounded():
    far = dict(TAKEOVER, far_distance_m=1.2, far_speed_mps=.15)
    state = CalibrationState("absolute", takeover=far)
    robot, live = pose((.3, .1, .7)), pose((.3, .1, .1))
    last, steps = robot, []
    for i in range(300):
        out, _, _ = state.update(live, live, robot, robot, True, False, True, now=i / 60)
        steps.append(np.linalg.norm(out[:3, 3] - last[:3, 3]) * 60)
        last = out
        assert bool(state.message) == (i / 60 < 4.)
    assert max(steps) < .15 * 1.51 and np.allclose(out, live)
    state = CalibrationState("absolute", takeover=far)
    assert state.update(pose((.3, .1, 2.)), live, robot, robot, True, False, True, now=0.)[0] is None


def test_approach_limit_holds_until_caught_up():
    from g1_xr_teleop.approach_limit import ApproachLimit
    limit = ApproachLimit(.6)
    q, goal = np.zeros(10), np.r_[np.full(5, .28), np.full(5, .3)]
    previous = q
    for i in range(80):
        out = np.array(limit.apply(goal, q, (i < 10, False), 1 / 60))
        relaxed = max(0, i - 9) * ApproachLimit.RELAX / 60
        assert np.max(np.abs(out - previous)[:5]) <= (.6 + relaxed) / 60 + 1e-9
        assert np.allclose(out[5:], .3)
        previous = out
    assert np.allclose(out, goal) and not limit.last

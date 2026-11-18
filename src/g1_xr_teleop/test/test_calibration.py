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


def test_unitree_absolute_gates_left_and_right_independently():
    state = CalibrationState("unitree_absolute")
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


def test_relative_clutch_captures_each_robot_pose_without_initial_jump():
    state = CalibrationState("relative_clutch")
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


def test_relative_clutch_applies_translation_and_rotation_deltas():
    state = CalibrationState(
        "relative_clutch", position_scale=0.5, rotation_scale=0.5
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
    state = CalibrationState("relative_clutch")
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
    state = CalibrationState("relative_clutch")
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
    state = CalibrationState("relative_clutch")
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
    state = CalibrationState("unitree_absolute")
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

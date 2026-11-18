from g1_xr_teleop.arm_hold_state import ArmHoldState
from g1_xr_teleop.safety_gate import (
    SafetyGate,
    controller_stream_is_fresh,
)
from g1_xr_teleop.teleop_types import (
    ControllerInput,
    ControllerStatus,
    XRFrame,
)


def test_squeeze_enables_are_independent():
    gate = SafetyGate(squeeze_threshold=0.2)
    controller = ControllerInput(left_squeeze=0.3, right_squeeze=0.1)

    assert gate.controller_enables(controller) == (True, False)

    controller.left_squeeze = 0.0
    controller.right_squeeze = 0.8
    assert gate.controller_enables(controller) == (False, True)


def test_disabling_deadman_enables_both_controllers():
    gate = SafetyGate(require_deadman=False)

    assert gate.controller_enables(ControllerInput()) == (True, True)


def test_stale_controller_stream_closes_both_gates():
    gate = SafetyGate()
    controller = ControllerInput(left_squeeze=1.0, right_squeeze=1.0)

    assert gate.controller_enables(controller, stream_healthy=True) == (
        True,
        True,
    )
    assert gate.controller_enables(controller, stream_healthy=False) == (
        False,
        False,
    )


def test_controller_stream_freshness_uses_event_age_not_value_changes():
    assert controller_stream_is_fresh(True, 10, 0.24, 0.25)
    assert not controller_stream_is_fresh(True, 10, 0.26, 0.25)
    assert not controller_stream_is_fresh(False, 10, 0.0, 0.25)
    assert not controller_stream_is_fresh(True, 0, 0.0, 0.25)


def test_recovered_stream_requires_each_squeeze_to_be_rearmed():
    gate = SafetyGate()
    controller = ControllerInput(left_squeeze=1.0, right_squeeze=1.0)

    gate.controller_enables(controller, stream_healthy=False)
    assert gate.controller_enables(controller, stream_healthy=True) == (
        False,
        False,
    )

    controller.left_squeeze = 0.0
    assert gate.controller_enables(controller, stream_healthy=True) == (
        False,
        False,
    )
    controller.left_squeeze = 1.0
    assert gate.controller_enables(controller, stream_healthy=True) == (
        True,
        False,
    )

    controller.right_squeeze = 0.0
    assert gate.controller_enables(controller, stream_healthy=True) == (
        True,
        False,
    )
    controller.right_squeeze = 1.0
    assert gate.controller_enables(controller, stream_healthy=True) == (
        True,
        True,
    )


def test_stale_stream_still_closes_gates_when_deadman_is_disabled():
    gate = SafetyGate(require_deadman=False)

    assert gate.controller_enables(
        ControllerInput(), stream_healthy=False
    ) == (False, False)
    safe, reasons = gate.evaluate(
        ControllerStatus(lowstate_online=True),
        XRFrame(motion_ready=True),
        controller_stream_healthy=False,
    )

    assert safe is False
    assert "XR controller command stream stale" in reasons


def test_released_arm_latches_measured_joint_positions():
    hold = ArmHoldState(10)
    current = [
        0.1,
        0.2,
        0.3,
        0.4,
        0.5,
        -0.1,
        -0.2,
        -0.3,
        -0.4,
        -0.5,
    ]
    target = [1.0] * 10

    hold.update(current, True, True)
    hold.update(current, True, False)
    left_only = hold.apply(target, True, False)

    assert left_only == [1.0] * 5 + current[5:]


def test_released_arm_hold_does_not_follow_later_measured_drift():
    hold = ArmHoldState(10)
    release_position = [0.1] * 5 + [-0.1, -0.2, -0.3, -0.4, -0.5]
    drifted_position = [0.2] * 5 + [0.3, 0.2, 0.1, 0.0, -0.1]

    hold.update(release_position, True, True)
    first_hold = hold.update(release_position, True, False)
    later_hold = hold.update(drifted_position, True, False)

    assert first_hold[5:] == release_position[5:]
    assert later_hold[5:] == release_position[5:]
    assert later_hold[:5] == drifted_position[:5]


def test_reengaging_arm_clears_latched_hold():
    hold = ArmHoldState(10)
    release_position = [0.1] * 10
    current = [0.2] * 10

    hold.update(release_position, True, True)
    hold.update(release_position, True, False)
    reference = hold.update(current, True, True)

    assert reference == current
    assert hold.snapshot()["right"]["latched"] is False

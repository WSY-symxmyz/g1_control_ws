from builtin_interfaces.msg import Time

from g1_xr_teleop.loco_command_mapper import LocoCommandMapper
from g1_xr_teleop.safety_gate import SafetyGate
from g1_xr_teleop.teleop_types import ControllerInput


def make_mapper():
    return LocoCommandMapper(0.5, 0.3, 0.8, 0.08, 0.15, True)


def test_left_squeeze_gates_translation_only():
    controller = ControllerInput(
        left_thumbstick=[-1.0, -1.0], right_thumbstick=[-1.0, 0.0]
    )

    msg = make_mapper().from_controller(
        controller, Time(), left_enabled=True, right_enabled=False
    )

    assert msg.vx == 0.5
    assert msg.vy == 0.3
    assert msg.omega == 0.0


def test_right_squeeze_gates_rotation_only():
    controller = ControllerInput(
        left_thumbstick=[-1.0, -1.0], right_thumbstick=[-1.0, 0.0]
    )

    msg = make_mapper().from_controller(
        controller, Time(), left_enabled=False, right_enabled=True
    )

    assert msg.vx == 0.0
    assert msg.vy == 0.0
    assert msg.omega == 0.8


def test_stale_stream_zeros_cached_nonzero_locomotion_input():
    controller = ControllerInput(
        left_squeeze=1.0,
        right_squeeze=1.0,
        left_thumbstick=[-1.0, -1.0],
        right_thumbstick=[-1.0, 0.0],
    )
    left_enabled, right_enabled = SafetyGate().controller_enables(
        controller,
        stream_healthy=False,
    )

    msg = make_mapper().from_controller(
        controller,
        Time(),
        left_enabled=left_enabled,
        right_enabled=right_enabled,
    )

    assert msg.vx == 0.0
    assert msg.vy == 0.0
    assert msg.omega == 0.0

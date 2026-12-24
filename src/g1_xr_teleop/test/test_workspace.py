import numpy as np
import pytest

from g1_xr_teleop.workspace import BOXES, LOWER, UPPER, Workspace


def pose(x, y, z):
    p = np.eye(4)
    p[:3, 3] = x, y, z
    return p


def test_box_mirrors_sides_and_warns_once():
    box = Workspace()
    left, right = box.clamp([pose(.3, .2, .1), pose(.3, -.2, .1)])
    np.testing.assert_allclose(left, pose(.3, .2, .1))
    np.testing.assert_allclose(right, pose(.3, -.2, .1))
    left, right = box.clamp([pose(.9, -.3, 1.), pose(0., .3, -1.)])
    np.testing.assert_allclose(left[:3, 3], [UPPER[0], LOWER[1], UPPER[2]])
    np.testing.assert_allclose(right[:3, 3], [LOWER[0], -LOWER[1], LOWER[2]])
    assert box.message
    box.clamp([pose(.9, -.3, 1.), None])
    assert not box.message


def test_no_box_changes_nothing():
    box = Workspace(*BOXES["none"])
    left, right = box.clamp([pose(2., -1., 3.), pose(-1., 1., -2.)])
    np.testing.assert_allclose(left, pose(2., -1., 3.))
    np.testing.assert_allclose(right, pose(-1., 1., -2.))
    assert not box.message


def test_wide_box_contains_the_first_and_reports_the_request():
    low, high = BOXES["wide"]
    assert (low <= LOWER).all() and (high >= UPPER).all()
    box = Workspace(low, high)
    left, right = box.clamp([pose(.5, 0., .6), pose(.9, 0., .1)])
    np.testing.assert_allclose(left[:3, 3], [.5, 0., .6])
    assert right[0, 3] == high[0] and box.hands[1] == [.9, 0., .1]


@pytest.mark.parametrize("change", [dict(allow_hardware_quest=False), dict(enable_loco=True),
                                    dict(require_deadman=False), dict(xr_backend="passthrough")])
def test_hardware_udp_requires_every_guard(change):
    from types import SimpleNamespace
    from g1_xr_teleop.xr_teleop_node import G1XRTeleopNode
    values = dict(xr_backend="udp", input_mode="controller", allow_hardware_quest=True,
                  enable_loco=False, require_deadman=True)
    node = SimpleNamespace(simulation=False, gravity=object(), clearance=object(), calibration=SimpleNamespace(mode="absolute"),
                           get_parameter=lambda key: SimpleNamespace(value=values[key]))
    assert G1XRTeleopNode._check_xr_backend(node) == "udp"
    values.update(change)
    with pytest.raises(ValueError):
        G1XRTeleopNode._check_xr_backend(node)


def test_clearance_model_and_guard():
    from g1_xr_teleop.clearance import ClearanceGuard
    guard = ClearanceGuard("left", .022)
    rest = np.array([.291, .224, -.02, .982, .085, .296, -.235, .02, .978, -.065])
    touching = np.r_[-.555, -.153, .149, .176, .405, rest[5:]]     # Live contact pose
    assert guard.distance(touching)[0][0] < .005 < .015 < guard.distance(rest)[0][0]
    # Leaving the resting pose is allowed although it starts inside the limit.
    lifted = rest + np.r_[-.05, .02, 0, 0, 0, np.zeros(5)]
    # Leaving the body is never blocked, but steps near a limit are small and averaged.
    away = rest
    for _ in range(25):
        away = np.array(guard.apply(lifted, away, (True, True)))
    np.testing.assert_allclose(away, lifted, atol=.01)
    guard.reset()
    # The first cycles after a grip must not kick any joint.
    for k in range(4):
        out = np.array(guard.apply(rest + .004, rest, (True, True), rest))
        assert np.max(np.abs(out - rest)) < .01
    free = np.r_[-.555, .25, .149, .176, .405, rest[5:]]
    guard = ClearanceGuard("left", .022)
    q = free
    for _ in range(60):
        want = q + np.clip(touching - q, -.02, .02)
        q = np.array(guard.apply(want, q, (True, False)))
    assert guard.active[0] and guard.distance(q)[0][0] >= .021
    # Moving away is not blocked. It may take a few bounded steps.
    for _ in range(25):
        q = np.array(guard.apply(q + np.clip(free - q, -.09, .09), q, (True, False)))
    np.testing.assert_allclose(q, free, atol=.01)


def test_stall_guard_relaxes_and_needs_release():
    from g1_xr_teleop.stall_guard import StallGuard
    guard = StallGuard(seconds=1.)
    q, push, still = np.zeros(10), np.r_[.1, np.zeros(9)], np.zeros(10)
    for i in range(60):
        out = guard.apply(push, q, still, (True, False), i / 60)
    assert out == push.tolist()
    # Moving again clears the timer.
    guard.apply(push, q, np.r_[.3, np.zeros(9)], (True, False), 1.)
    assert guard.apply(push, q, still, (True, False), 1.1) == push.tolist()
    out = guard.apply(push, q, still, (True, False), 2.2)
    assert out == q.tolist() and "blocked" in guard.message
    assert guard.apply(push, q, still, (True, False), 2.3) == q.tolist()
    guard.apply(push, q, still, (False, False), 2.4)
    assert guard.apply(push, q, still, (True, False), 2.5) == push.tolist()


def test_ik_stays_inside_the_controller_joint_limits():
    import runpy
    from pathlib import Path
    from g1_xr_teleop.native_optimization_ik import NativeOptimizationIK
    launch = Path(__file__).parents[1] / "launch/quest_robot.launch.py"
    lower, upper = runpy.run_path(str(launch))["controller_limits"]()
    ik = NativeOptimizationIK("G1ARM5", urdf_model="left", rotation_weight=.1, max_output_step_rad=.1,
                              filter_weights=(1.,), joint_lower=lower, joint_upper=upper)
    q = np.zeros(10)
    for _ in range(80):              # Raised, where the elbow would fold past 2.0 rad
        q, _ = ik.solve_ik(pose(.39, .2, .6), pose(.21, -.2, .6), q)
    q = np.array(q)
    assert (q >= np.array(lower) - 1e-6).all() and (q <= np.array(upper) + 1e-6).all()
    assert q[3] <= 1.98 + 1e-6


def pressed_shake(**settings):
    """Command change per cycle while a noisy hand presses the gripper into the belly.

    Hand pose from the hardware run in which the arm shook against the 5 mm limit.
    """
    from g1_xr_teleop.clearance import ClearanceGuard
    from g1_xr_teleop.native_optimization_ik import NativeOptimizationIK
    ik = NativeOptimizationIK("G1ARM5", urdf_model="left", rotation_weight=.1, max_output_step_rad=.1,
                              filter_weights=(1.,), regularization_weight=.001, smooth_weight=.01,
                              min_abduction_rad=.06)
    guard = ClearanceGuard("left", .005)
    for name, value in settings.items():
        setattr(guard, name, value)
    command = np.array([-.02, 1.2, -.93, -.75, -.25, .3, -.23, .02, .97, -.1])
    arm, rng = command.copy(), np.random.default_rng(0)
    goal = np.eye(4)
    u, _, v = np.linalg.svd([[.195, -.965, .177], [-.979, -.182, .088], [-.052, -.191, -.98]])
    goal[:3, :3] = u @ v
    sent, closest = [], 1.
    for i in range(300):
        goal[:3, 3] = [.10, .028, .116] + rng.normal(size=3) * .0005
        start = np.clip(command, arm - .09, arm + .09)
        q, _ = ik.solve_ik(goal, ik.forward_kinematics(start)[1], start)
        command = np.array(guard.apply(q, start, (True, False), arm))
        arm = arm + np.clip(.35 * (command - arm), -.025, .025)
        closest = min(closest, guard.distance(arm)[0][0])
        sent.append(command[:5])
    return float(np.sqrt(np.mean(np.diff(sent[60:], 2, axis=0)**2))), closest


def test_arm_does_not_shake_when_pressed_to_the_body():
    quiet, closest = pressed_shake()
    rough, _ = pressed_shake(NEAR_STEP=.06, SMOOTH=1.)
    assert closest > .002
    assert quiet < .4 * rough, (quiet, rough)

import numpy as np
import pytest

from g1_xr_teleop.native_input import Stream, parse_packet, device


def packet(grip=0.):
    return ("l:1 0 0 -0.2 0 1 0 -0.1 0 0 1 -0.45 0 0 0 1 |"
            "r:1 0 0 0.2 0 1 0 -0.1 0 0 1 -0.45 0 0 0 1 &"
            "R,B,rightJS -1 0.5,rightTrig 0.25,rightGrip 0,"
            f"L,X,Y,leftJS 0 0,leftTrig 1,leftGrip {grip}")


def test_native_basis_buttons():
    f = parse_packet(packet(.8))
    assert f.head_pose is None
    np.testing.assert_allclose(f.left_wrist_pose[:3, 3], [.6, .2, .35])
    np.testing.assert_allclose(f.right_wrist_pose[:3, 3], [.6, -.2, .35])
    c = f.controller
    assert c.right_b_button and c.left_x_button and c.left_y_button
    assert c.right_thumbstick == [-1., .5]
    assert (c.left_trigger, c.right_trigger, c.left_squeeze) == (0., 7.5, .8)


@pytest.mark.parametrize("bad", [packet(2.), packet().replace("leftTrig 1","leftTrig nan"),
                                 packet().replace("R,B,", ""), "l:0 0&R", "&",
                                 packet().replace("1 0 0 -0.2", "0 0 0 -0.2")])
def test_bad_packet_disarms(bad):
    s = Stream()
    s.accept(packet(), 1.)
    assert s.read(1.).motion_ready
    s.accept(bad, 1.01)
    s.accept(packet(1.), 1.02)
    assert not s.read(1.03).motion_ready


def test_timeout_and_right_a():
    s = Stream()
    s.accept(packet(1.), 1.)
    assert not s.read(1.).motion_ready
    s.accept(packet(), 1.1)
    s.accept(packet(1.), 1.2)
    assert s.read(1.21).motion_ready
    assert not s.read(1.46).motion_ready
    s.accept(packet(1.), 1.47)
    assert not s.read(1.48).motion_ready
    s.accept(packet(), 1.5)
    s.accept(packet(1.).replace("R,B,", "R,A,"), 1.6)
    assert s.read(1.61).controller.right_a_button and not s.read(1.61).motion_ready
    s.accept(packet(1.), 1.7)
    assert not s.read(1.71).motion_ready


def test_transport_selection():
    with pytest.raises(ValueError):
        device("wifi", "")
    with pytest.raises(ValueError):
        device("usb", "192.0.2.1:5555")


@pytest.mark.parametrize("model", ("both", "left", "right", "mfc_only", "stock", "dex1"))
@pytest.mark.parametrize("mode", ("relative", "absolute"))
def test_pose_mapping_and_ik(model, mode):
    from g1_changer_description import grippers
    from g1_xr_teleop.calibration import CalibrationState
    from g1_xr_teleop.native_optimization_ik import NativeOptimizationIK
    ik = NativeOptimizationIK("G1ARM5", urdf_model=model)
    q = np.zeros(10)
    anchor = ik.forward_kinematics(q)
    frame = parse_packet(packet(1.))
    poses = (frame.left_wrist_pose, frame.right_wrist_pose)
    state = CalibrationState(mode)
    state.update(*poses, *anchor, True, True, True, True)
    moved = [p.copy() for p in poses]
    moved[0][2, 3] += .02
    left, right, _ = state.update(*moved, *anchor, True, True, True, True)
    if mode == "relative":
        np.testing.assert_allclose(left[:3,3]-anchor[0][:3,3], [0,0,.02], atol=1e-8)
        np.testing.assert_allclose(right, anchor[1])
    else:
        np.testing.assert_allclose(left, moved[0])
        for side, pose in zip(("left", "right"), (left, right)):
            if side in grippers(model):
                pose[:3, 1:3] *= -1
    out, _ = ik.solve_ik(left, right, q)
    assert np.isfinite(out).all() and np.max(abs(out)) <= .100001
    if mode == "relative":
        assert ik.diagnostics.accepted and np.max(abs(out[:5])) > .001


@pytest.mark.parametrize("existing", [True, False])
@pytest.mark.parametrize("reader,package,tag", [
    ("native", "com.rail.oculus.teleop", "wE9ryARX"),
    ("passthrough", "com.asanolab.g1.questreader", "G1QuestPose"),
])
def test_native_launch_once(monkeypatch, existing, reader, package, tag):
    from unittest.mock import MagicMock
    from g1_xr_teleop import native_input as native
    monkeypatch.setattr(native, "device", lambda *_: ["adb", "-d"])
    run = MagicMock()
    run.return_value.stdout = "123" if existing else ""
    monkeypatch.setattr(native.subprocess, "run", run)
    start = MagicMock(return_value="Status: ok")
    monkeypatch.setattr(native.subprocess, "check_output", start)
    monkeypatch.setattr(native.subprocess, "Popen", MagicMock())
    source = native.NativeInput("usb", "", reader=reader)
    assert run.call_args.args[0][-1] == package
    assert tag + ":I" in native.subprocess.Popen.call_args.args[0]
    if not existing:
        assert start.call_args.args[0][-1] == package + "/.MainActivity"
    source.close()
    assert start.call_count == int(not existing)


@pytest.mark.parametrize("backend", ["native", "passthrough", "udp"])
def test_apk_refuses_non_simulation_before_adb(backend):
    from types import SimpleNamespace
    from g1_xr_teleop.xr_teleop_node import G1XRTeleopNode
    node = SimpleNamespace(simulation=False, get_parameter=lambda key: SimpleNamespace(value=backend))
    with pytest.raises(ValueError, match="simulated controller"):
        G1XRTeleopNode._make_xr_input(node)


@pytest.mark.parametrize("simulation,value,expected", [(True, 0., .1), (True, .5, .5), (False, 0., 0.)])
def test_rotation_weight_default_is_simulation_only(simulation, value, expected):
    from types import SimpleNamespace
    from g1_xr_teleop.xr_teleop_node import G1XRTeleopNode
    node = SimpleNamespace(simulation=simulation, get_parameter=lambda key: SimpleNamespace(value=value))
    assert G1XRTeleopNode._rotation_weight(node) == expected

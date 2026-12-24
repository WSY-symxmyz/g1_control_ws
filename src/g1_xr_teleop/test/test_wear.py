"""The headset may hang on the neck. The same hand pose must give the same targets."""
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from g1_xr_teleop import quest_link as link
from g1_xr_teleop.operator_frame import OperatorFrame, change_basis
from g1_xr_teleop.wear_profile import WearProfile, load_wear
from g1_xr_teleop.wear_setup import Capture, combine, compare

HEAD, NECK = np.array([.3, 1.6, .5]), np.array([0., -.32, -.12])      # OpenXR: y up, -z forward


def pose(position, rotation):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = rotation.as_matrix(), position
    return m


def scene(yaw, hang=(-65, 0, 0), slip=(0., 0., 0.), lift=0.):
    """Headset on the head, headset on the neck, left and right controller."""
    turn = Rotation.from_euler("y", yaw, degrees=True)
    grip = turn * Rotation.from_euler("x", -45, degrees=True)
    hang = Rotation.from_euler("xyz", hang, degrees=True) * Rotation.from_euler("x", lift, degrees=True)
    hands = [pose(HEAD + turn.apply([x, -.5, -.3]), grip) for x in (-.15, .15)]
    return pose(HEAD, turn), pose(HEAD + turn.apply(NECK + slip), turn * hang), *hands


def measured(**kw):
    head, neck, left, right = [change_basis(p) for p in scene(25., **kw)]
    return combine([compare((head, left, right), (neck, left, right))])


@pytest.mark.parametrize("hang", [(-65, 0, 0), (-95, 12, -8), (30, -10, 5)])
@pytest.mark.parametrize("yaw", [25., -140.])
def test_neck_and_head_calibration_agree(hang, yaw):
    profile = measured(hang=hang)
    head, neck, left, right = scene(yaw, hang=hang)
    on_head, on_neck = OperatorFrame(), OperatorFrame(wear=profile)
    on_head.calibrate([head] * 20, [left] * 20, [right] * 20)
    on_neck.calibrate([neck] * 20, [left] * 20, [right] * 20)
    moved = [p.copy() for p in (left, right)]
    moved[0][:3, 3] += [.1, .2, -.05]
    moved[1][:3, :3] = moved[1][:3, :3] @ Rotation.from_euler("z", 30, degrees=True).as_matrix()
    for a, b in zip(on_head.targets(*moved), on_neck.targets(*moved)):
        np.testing.assert_allclose(a, b, atol=1e-9)


def test_strap_changes_hardly_matter():
    profile = measured()
    head, neck, left, right = scene(0., slip=(.01, -.05, .03), lift=15.)
    a, b = OperatorFrame(), OperatorFrame(wear=profile)
    a.calibrate([head] * 20, [left] * 20, [right] * 20)
    b.calibrate([neck] * 20, [left] * 20, [right] * 20)
    left[:3, 3] += [0., .2, -.2]
    np.testing.assert_allclose(a.targets(left, right)[0], b.targets(left, right)[0], atol=2e-3)


def test_wrong_wear_setting_is_rejected():
    head, neck, left, right = scene(0.)
    with pytest.raises(ValueError):
        OperatorFrame().calibrate([neck] * 20, [left] * 20, [right] * 20)
    with pytest.raises(ValueError):
        OperatorFrame(wear=measured()).calibrate([head] * 20, [left] * 20, [right] * 20)


def test_profile_file_and_missing_profile(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    assert load_wear("head") is None
    with pytest.raises(ValueError, match="quest_wear_setup"):
        load_wear("neck")
    profile = measured()
    profile.save()
    np.testing.assert_allclose(load_wear("neck").tilt, profile.tilt)
    with pytest.raises(ValueError):
        WearProfile(np.zeros((3, 3)), [0, 0, 0])


def test_setup_records_only_still_visible_controllers():
    capture, seen = Capture(log=lambda t: None), []
    every = (link.FOCUSED | link.HEAD_VALID | link.LEFT_VALID | link.RIGHT_VALID | link.HEAD_TRACKED
             | link.LEFT_TRACKED | link.RIGHT_TRACKED)

    def hold(flags, shake=0., space=1):
        for i in range(110):
            t = int((len(seen) + 1) * 1e9 / 72)
            seen.append(t)
            q = (0., 0., 0., 1.)
            capture.accept(link.Sample(len(seen), t, t, t, (0,) * 4, space, 0, flags,
                                       link.BUTTON_X if i > 5 else 0, (0., 1.6, 0., *q),
                                       (-.2 + shake * (i % 2), 1.1, -.35, *q), (.2, 1.1, -.35, *q),
                                       (0.,) * 4, (0.,) * 4), t, None)
    hold(every & ~link.LEFT_TRACKED)
    hold(every, shake=.05)
    assert not capture.shots
    hold(every)
    hold(every, space=2)
    assert len(capture.shots) == 2 and capture.shots[0][1] != capture.shots[1][1]

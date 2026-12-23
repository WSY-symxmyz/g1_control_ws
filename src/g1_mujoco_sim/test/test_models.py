import numpy as np
import pinocchio as pin
import pytest

from g1_changer_description import CONFIGS
from g1_changer_description.arms import arm_robots
from g1_mujoco_sim.core import ArmSimulation


@pytest.mark.parametrize("config", CONFIGS)
def test_mujoco_matches_pinocchio(config):
    sim = ArmSimulation(config)
    _, robot = arm_robots(config)
    for angle in (0., 2.7, 5.4):
        sim.opening = dict.fromkeys(sim.opening, angle)
        sim.data.qpos[sim.qid] = np.linspace(-.35, .4, 10)
        sim.forward()
        for position in sim.fingers.values():
            assert position == pytest.approx(.040003886 * angle / 5.4)
        pin.framesForwardKinematics(robot.model, robot.data, sim.q)
        for body, name in zip(sim.tcp, ("L_ee", "R_ee")):
            frame = robot.data.oMf[robot.model.getFrameId(name)]
            np.testing.assert_allclose(sim.data.xpos[body], frame.translation, atol=1e-6)
            np.testing.assert_allclose(sim.data.xmat[body].reshape(3, 3), frame.rotation, atol=1e-6)
        np.testing.assert_allclose(sim.data.qfrc_bias[sim.vid],
                                   sim.gravity.compute(sim.q, sim.fingers), atol=1e-5)

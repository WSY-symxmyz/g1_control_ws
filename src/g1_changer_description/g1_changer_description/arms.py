import numpy as np
import pinocchio as pin

from . import ARM_NAMES, SIDES, model_path


def arm_robots(config):
    full = pin.buildModelFromUrdf(str(model_path(config)))
    locked = [i for i, name in enumerate(full.names) if i and name not in ARM_NAMES]
    model = pin.buildReducedModel(full, locked, pin.neutral(full))
    if tuple(model.names[1:]) != ARM_NAMES:
        raise ValueError("Unexpected arm order in " + config)
    for side, alias in zip(SIDES, ("L_ee", "R_ee")):
        frame = model.frames[model.getFrameId(side + "_gripper_tcp")]
        model.addFrame(pin.Frame(alias, frame.parentJoint, frame.placement, pin.FrameType.OP_FRAME))
    return pin.RobotWrapper(model=full), pin.RobotWrapper(model=model)


class Gravity:
    """Arm torques in ARM_NAMES order, including measured slider positions in metres."""
    def __init__(self, config):
        self.model = pin.buildModelFromUrdf(str(model_path(config)))
        self.data = self.model.createData()
        self.q = pin.neutral(self.model)
        self.arm = [self.model.joints[self.model.getJointId(n)].idx_q for n in ARM_NAMES]
        self.sliders = {n: self.model.joints[i].idx_q for i, n in enumerate(self.model.names)
                        if "finger_joint" in n}

    def compute(self, arm, fingers=None, gravity=(0., 0., -9.81)):
        self.q[self.arm] = arm
        for name, index in self.sliders.items():
            self.q[index] = (fingers or {}).get(name, 0.)
        self.model.gravity.linear = np.asarray(gravity, dtype=float)
        return pin.computeGeneralizedGravity(self.model, self.data, self.q)[self.arm]

"""Shared G1 arm conventions for Pinocchio and MuJoCo."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory

SHARE = Path(get_package_share_directory("g1_changer_description"))
CONFIGS = ("both", "left", "right", "mfc_only", "stock", "dex1")
SIDES = ("left", "right")
COMMAND_NAMES = tuple(f"{s}_{name}" for s in SIDES for name in
                      ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow_pitch", "elbow_roll"))
ARM_NAMES = tuple(name.replace("elbow_pitch", "elbow").replace("elbow_roll", "wrist_roll")
                  + "_joint" for name in COMMAND_NAMES)


def model_path(config):
    if config not in CONFIGS:
        raise ValueError(f"Unknown G1 model: {config}")
    return SHARE / "urdf" / f"{config}.urdf"


def grippers(config):
    model_path(config)
    return tuple(s for s in SIDES if config in ("both", "dex1", s))

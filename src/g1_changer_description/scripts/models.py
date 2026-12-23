"""Shared model selection for source and installed executables."""
from pathlib import Path
import xml.etree.ElementTree as ET

SHARE = Path(__file__).resolve().parents[1]
if not (SHARE / "urdf").is_dir():
    from ament_index_python.packages import get_package_share_directory
    SHARE = Path(get_package_share_directory("g1_changer_description"))

CONFIGS = tuple(sorted(path.stem for path in (SHARE / "urdf").glob("*.urdf")))


def urdf(config):
    if config not in CONFIGS:
        raise ValueError(f"Unknown configuration: {config}")
    return SHARE / "urdf" / (config + ".urdf")


def robot(config):
    return ET.parse(urdf(config)).getroot()


def joints(config):
    return [j for j in robot(config).findall("joint") if j.get("type") != "fixed"]

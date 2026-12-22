import json
import subprocess
from pathlib import Path

import pytest
from ament_index_python.packages import get_package_share_directory

from manipulapy_ros.robot import PandaRobot


@pytest.fixture(scope="session")
def panda_xml() -> str:
    """Panda URDF as the demo builds it: with inertias, soft limits and the hand."""
    share = get_package_share_directory("moveit_resources_panda_moveit_config")
    command = ["xacro", f"{share}/config/panda.urdf.xacro"]
    return subprocess.run(command, check=True, capture_output=True, text=True).stdout


@pytest.fixture(scope="session")
def plain_panda_xml() -> str:
    """MoveIt's plain panda.urdf, which has no inertias."""
    share = get_package_share_directory("moveit_resources_panda_description")
    return Path(share, "urdf", "panda.urdf").read_text()


@pytest.fixture(scope="session")
def reference() -> dict:
    """Pinocchio ground truth; rad, m, Nm, poses of panda_link8 in panda_link0."""
    return json.loads(Path(__file__).with_name("panda_reference.json").read_text())


@pytest.fixture(scope="session")
def robot(panda_xml: str) -> PandaRobot:
    return PandaRobot(panda_xml)

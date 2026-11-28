from pathlib import Path
from xml.etree import ElementTree

from ringfour_agent import AGENT_VERSION


def test_ros_package_version_matches_agent_version():
    package = Path(__file__).resolve().parents[1] / "src/ringfour_agent/package.xml"
    assert ElementTree.parse(package).findtext("version") == AGENT_VERSION

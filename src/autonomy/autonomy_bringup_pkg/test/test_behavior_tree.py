"""The behaviour tree must not reuse the path of a previous goal."""

from pathlib import Path
import xml.etree.ElementTree as ET

import pytest

BT_XML = Path(__file__).resolve().parents[1] / 'behavior_trees' / 'orca4_bt.xml'


@pytest.mark.parametrize('port', ['xy_goal_tolerance', 'z_goal_tolerance'])
def test_a_path_is_only_reused_for_its_own_goal(port):
    # With 20 m in z, the path to a waypoint was reused for the next one straight above it, so
    # that waypoint counted as reached without moving (sim, 2026-12-17).
    checks = list(ET.parse(BT_XML).getroot().iter('IsStraightPathValid'))
    assert checks
    for check in checks:
        assert check.get('goal') == '{goal}'
        assert float(check.get(port)) <= 0.1

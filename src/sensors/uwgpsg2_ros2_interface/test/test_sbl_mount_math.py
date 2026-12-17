import json
import os
import sys

import pytest

# Same import style as the other tests in this folder: they put the module folder on sys.path, and then
# its uwgpsg2_ros2_interface.py shadows the package (a package import failed in colcon test, 2026-12-16).
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "uwgpsg2_ros2_interface"))
from sbl_mount_math import (  # noqa: E402
    DEFAULT_MOUNT, MOUNTS, lever_arm, mount_message, parse_mount_message)


def test_cad_values():
    # 2026-12-10 / 12-11 CAD, base_link FLU (x = -Y_cad, y = +X_cad, z = +Z_cad)
    assert lever_arm("top") == (-0.661783, 0.00025, 0.198384)
    assert lever_arm("bottom") == (-0.661783, -0.00025, -0.158384)


def test_default_is_top_and_names_case_insensitive():
    assert DEFAULT_MOUNT == "top"
    assert lever_arm(" Bottom ") == MOUNTS["bottom"]


def test_unknown_mount_raises():
    with pytest.raises(ValueError):
        lever_arm("side")


def test_message_round_trip():
    msg = mount_message("bottom")
    assert json.loads(msg)["mount"] == "bottom"
    assert parse_mount_message(msg) == ("bottom", MOUNTS["bottom"])


def test_malformed_message_raises():
    with pytest.raises(ValueError):
        parse_mount_message(json.dumps({"mount": "top", "lever_arm_m": [1, 2]}))

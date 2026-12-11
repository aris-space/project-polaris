import json

import pytest

from uwgpsg2_ros2_interface.sbl_mount_math import (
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

import json

import numpy as np
import pytest

from ekf_localization_pkg.sbl_fusion_math import lever_from_mount_msg


def test_bottom_mount_payload():
    mount, arm = lever_from_mount_msg(json.dumps(
        {"mount": "bottom", "lever_arm_m": [-0.661783, -0.00025, -0.158384]}))
    assert mount == "bottom"
    assert np.allclose(arm, [-0.661783, -0.00025, -0.158384])
    # locator depth = base_link depth - lever z: the bottom locator sits 0.158 m deeper
    assert 2.0 - arm[2] == pytest.approx(2.158384)


@pytest.mark.parametrize("payload", [
    {"mount": "top", "lever_arm_m": [1.0, 2.0]},
    {"mount": "top"},
    {"mount": "top", "lever_arm_m": [1.0, float("nan"), 0.0]},
])
def test_malformed_payload_raises(payload):
    with pytest.raises(ValueError):
        lever_from_mount_msg(json.dumps(payload))

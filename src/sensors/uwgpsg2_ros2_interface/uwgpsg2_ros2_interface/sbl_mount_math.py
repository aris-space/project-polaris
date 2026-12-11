"""SBL locator mount positions (ROS-free, unit-testable).

base_link -> sbl_link translation [m] in base_link FLU, from the CAD (Onshape, BASE_LINK of Origin ->
WATERLINKED_SBL_LINK; mapping x = -Y_cad, y = +X_cad, z = +Z_cad). No rotation: the locator is a point.

    top     locator on the top of the hull (2026-12-10 CAD)
    bottom  locator on the underside (2026-12-11 CAD: X -0.250, Y 661.783, Z -158.384 mm)
"""

import json

MOUNTS = {
    "top": (-0.661783, 0.00025, 0.198384),
    "bottom": (-0.661783, -0.00025, -0.158384),
}
DEFAULT_MOUNT = "top"


def lever_arm(mount: str):
    """Lever arm (x, y, z) of a mount name; raises ValueError for an unknown name."""
    key = str(mount).strip().lower()
    if key not in MOUNTS:
        raise ValueError(f"unknown SBL mount '{mount}' (choose {', '.join(MOUNTS)})")
    return MOUNTS[key]


def mount_message(mount: str) -> str:
    """JSON payload of /sbl/mount."""
    key = str(mount).strip().lower()
    return json.dumps({"mount": key, "lever_arm_m": list(lever_arm(key))})


def parse_mount_message(data: str):
    """(mount, (x, y, z)) from a /sbl/mount payload; raises ValueError if it is malformed."""
    d = json.loads(data)
    arm = d.get("lever_arm_m")
    if not isinstance(arm, (list, tuple)) or len(arm) != 3:
        raise ValueError(f"bad lever_arm_m in /sbl/mount: {arm!r}")
    return str(d.get("mount", "")), tuple(float(v) for v in arm)

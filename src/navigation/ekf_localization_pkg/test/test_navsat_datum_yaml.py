"""navsat_transform datum: 3rd value is YAW (rad), must be 0.0 - not the altitude (12-13: 453 m -> 35.9 deg)."""

import yaml

from ekf_localization_pkg.gnss_datum_watchdog import navsat_datum_yaml


def test_datum_third_value_is_zero_yaw_not_altitude():
    d = yaml.safe_load(navsat_datum_yaml(47.328912345678, 8.572803112233))
    assert d["navsat_transform_node"]["ros__parameters"]["datum"] == [47.328912345678, 8.572803112233, 0.0]


def test_full_precision():
    d = yaml.safe_load(navsat_datum_yaml(47.1234567890123, 8.5))
    assert d["navsat_transform_node"]["ros__parameters"]["datum"][0] == 47.1234567890123

"""startup_manager: typed service requests and live (choices_from) arguments for step 11 / 12."""

import pytest

sm = pytest.importorskip("config_pkg.startup_manager")
pytest.importorskip("custom_msgs.srv")


class _Fake:
    """Just the state _resolve_args reads."""

    _resolve_args = sm.StartupManager._resolve_args
    _live_choices = sm.StartupManager._live_choices
    _live_default = sm.StartupManager._live_default

    def __init__(self, v):
        self.v = v


def test_fill_request_casts_to_field_type():
    srv = sm.import_srv("custom_msgs/srv/GoToWaypoint")
    req = sm.fill_request(srv, {"index": "{index}"}, {"index": "3"})
    assert req.index == 3 and isinstance(req.index, int)
    with pytest.raises(ValueError):
        sm.fill_request(srv, {"nope": "1"}, {})


def test_choices_from_catalog_and_active_waypoints():
    f = _Fake({"mission_catalog": ["a.csv", "ice.csv", "pool.csv"],
               "mission_active": ("ice", 4, True, "ice.csv")})
    load = {"args": [{"name": "mission_file", "type": "choice", "choices_from": "mission_catalog",
                      "default": "sbl_line_goldbach.csv", "choices": ["sbl_line_goldbach.csv"]}]}
    (spec,) = f._resolve_args(load)
    assert spec["choices"] == ["a.csv", "ice.csv", "pool.csv"] and spec["default"] == "ice.csv"
    go = {"args": [{"name": "index", "type": "choice", "choices_from": "active_waypoints",
                    "default": "1"}]}
    (spec,) = f._resolve_args(go)
    assert spec["choices"] == ["1", "2", "3", "4"] and spec["default"] == "1"
    assert sm.validate_arg(spec, "4") == "4"
    with pytest.raises(ValueError):
        sm.validate_arg(spec, "5")


def test_choices_from_falls_back_to_static_list_without_data():
    f = _Fake({})
    load = {"args": [{"name": "mission_file", "type": "choice", "choices_from": "mission_catalog",
                      "default": "x.csv", "choices": ["x.csv", "y.csv"]}]}
    (spec,) = f._resolve_args(load)
    assert spec["choices"] == ["x.csv", "y.csv"] and spec["default"] == "x.csv"


def test_steps_yaml_step12_uses_mission_control():
    import os
    import yaml
    path = os.path.join(os.path.dirname(__file__), "..", "config", "startup_steps.yaml")
    steps = {s["id"]: s for s in yaml.safe_load(open(path))["steps"]}
    acts = {a["id"]: a for a in steps["mission"]["actions"]}
    assert acts["run"]["service"] == "/mission_control/run"
    assert acts["go"]["srv"] == "custom_msgs/srv/GoToWaypoint"
    assert {"stop_hold", "abort"} <= set(acts)
    assert steps["nav2"]["actions"][0]["service"] == "/mission_control/activate_nav2"
    sm.import_srv(acts["go"]["srv"])  # importable

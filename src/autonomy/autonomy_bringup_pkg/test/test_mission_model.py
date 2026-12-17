"""Mission file parsing, ENU transform and file helpers.

mission_model is pure Python, so no ROS is needed.
"""

import math
from pathlib import Path

import pytest

from autonomy_bringup_pkg.mission_model import (
    ACTION_PASS,
    ACTION_SURFACE,
    ACTION_WAIT,
    DEFAULT_DELTA_Z_M,
    DEFAULT_HOLD_S,
    MissionFormatError,
    parse_mission_csv,
    read_mission_file,
    resolve_mission_path,
    sanitize_name,
    waypoints_to_enu,
    write_atomic,
)

MISSIONS = Path(__file__).resolve().parents[1] / 'missions'
GOLDBACH = (47.3288941, 8.5727030, 453.0)


# ---------------------------------------------------------------- the files in missions/ still
# load


@pytest.mark.parametrize('csv_file', sorted(MISSIONS.glob('*.csv')), ids=lambda p: p.name)
def test_every_mission_file_parses(csv_file):
    m = read_mission_file(csv_file)
    assert m.name == csv_file.stem
    assert len(m.waypoints) >= 1


def test_ice_measurement_short_is_surface_at_every_waypoint():
    m = read_mission_file(MISSIONS / 'ice_measurement_goldbach_short.csv')
    assert len(m.waypoints) == 5
    for wp in m.waypoints:
        assert wp.action == ACTION_SURFACE
        assert wp.depth == 1.5 and wp.alt is None
        assert wp.rise_cap_m == 1.5 and wp.hold_s == 20.0


def test_sbl_line_is_pass_only():
    m = read_mission_file(MISSIONS / 'sbl_line_goldbach.csv')
    assert {wp.action for wp in m.waypoints} == {ACTION_PASS}
    assert all(wp.alt == 453.0 and wp.depth is None for wp in m.waypoints)


# ---------------------------------------------------------------- columns and actions

HEADER = 'lat,lon,depth,action,hold_s,delta_z_m\n'


def test_action_column():
    m = parse_mission_csv(
        HEADER + '47.0,8.0,1.5,pass,,\n'
        '47.0,8.0,2.0,wait,30,\n'
        '47.0,8.0,2.5,surface,20,2.5\n'
        '47.0,8.0,3.0,SURFACE,,\n'
    )
    a, b, c, d = m.waypoints
    assert (a.action, a.hold_s, a.rise_cap_m) == (ACTION_PASS, 0.0, 0.0)
    assert (b.action, b.hold_s) == (ACTION_WAIT, 30.0)
    assert (c.action, c.hold_s, c.rise_cap_m) == (ACTION_SURFACE, 20.0, 2.5)
    # surface without hold_s / delta_z_m: default hold, rise cap = the row's depth
    assert (d.action, d.hold_s, d.rise_cap_m) == (ACTION_SURFACE, DEFAULT_HOLD_S, 3.0)


def test_legacy_up_down_columns():
    m = parse_mission_csv(
        'lat,lon,alt,up_down,delta_z_m,hold_s\n'
        '47.0,8.0,450,1,2.0,3.0\n'
        '47.0,8.0,450,1,,\n'
        '47.0,8.0,450,0,,\n'
        '47.0,8.0,450,,,15\n'
    )
    s1, s2, p, w = m.waypoints
    assert (s1.action, s1.rise_cap_m, s1.hold_s) == (ACTION_SURFACE, 2.0, 3.0)
    assert (s2.action, s2.rise_cap_m, s2.hold_s) == (
        ACTION_SURFACE,
        DEFAULT_DELTA_Z_M,
        DEFAULT_HOLD_S,
    )
    assert p.action == ACTION_PASS
    assert (w.action, w.hold_s) == (ACTION_WAIT, 15.0)  # explicit hold_s without up_down = wait


def test_vertical_bump_alias():
    m = parse_mission_csv('lat,lon,alt,vertical_bump\n47.0,8.0,450,yes\n')
    assert m.waypoints[0].action == ACTION_SURFACE


def test_comments_and_blank_lines_are_skipped():
    m = parse_mission_csv(HEADER + '# a comment, with commas\n\n47.0,8.0,1.0,,,\n#47.1,8.1,1,,,\n')
    assert len(m.waypoints) == 1


def test_depth_is_positive_down_and_alt_optional():
    m = parse_mission_csv('lat,lon,alt,depth\n47.0,8.0,,-2.0\n47.0,8.0,451.5,\n')
    assert m.waypoints[0].depth == 2.0 and m.waypoints[0].alt is None
    assert m.waypoints[1].depth is None and m.waypoints[1].alt == 451.5


@pytest.mark.parametrize(
    'text, needle',
    [
        ('lat,lon\n47,8\n', 'alt and/or depth'),
        ('', 'header'),
        (HEADER, 'no waypoints'),
        (HEADER + '47.0,8.0,,,,\n', 'line 2: needs alt or depth'),
        (HEADER + 'x,8.0,1,,,\n', 'line 2: lat'),
        (HEADER + '47.0,8.0,1,jump,,\n', "action 'jump'"),
        (HEADER + '47.0,8.0,1,wait,,\n', 'wait needs hold_s'),
        (HEADER + '47.0,8.0,1,wait,-1,\n', 'hold_s'),
        (HEADER + '47.0,8.0,40,,,\n', 'exceeds'),
        (HEADER + '95.0,8.0,1,,,\n', 'out of range'),
        (HEADER + '47.0,8.0,nan,,,\n', 'finite'),
    ],
)
def test_errors_name_the_problem(text, needle):
    with pytest.raises(MissionFormatError, match=needle):
        parse_mission_csv(text)


# ---------------------------------------------------------------- ENU


def test_depth_rows_get_z_minus_depth_independent_of_datum_alt():
    m = parse_mission_csv(HEADER + f'{GOLDBACH[0]},{GOLDBACH[1]},1.5,,,\n')
    for alt0 in (453.0, 455.0, 400.0):
        ((e, n, u),) = waypoints_to_enu(m.waypoints, (GOLDBACH[0], GOLDBACH[1], alt0))
        assert u == -1.5
        assert abs(e) < 1e-6 and abs(n) < 1e-6


def test_enu_distance_matches_the_sbl_line_spacing():
    # ice_measurement_goldbach_short: stations 3 m apart along the line.
    m = read_mission_file(MISSIONS / 'ice_measurement_goldbach_short.csv')
    enu = waypoints_to_enu(m.waypoints, GOLDBACH)
    for (e1, n1, _), (e2, n2, _) in zip(enu, enu[1:]):
        assert math.hypot(e2 - e1, n2 - n1) == pytest.approx(3.0, abs=0.05)


def test_alt_rows_are_relative_to_the_datum():
    m = parse_mission_csv('lat,lon,alt\n' f'{GOLDBACH[0]},{GOLDBACH[1]},451.0\n')
    ((_, _, u),) = waypoints_to_enu(m.waypoints, GOLDBACH)
    assert u == pytest.approx(-2.0, abs=1e-6)


# ---------------------------------------------------------------- files


@pytest.mark.parametrize(
    'raw, expected',
    [
        ('Lake test A', 'Lake_test_A'),
        ('ice_measurement_goldbach_short.csv', 'ice_measurement_goldbach_short'),
        ('../../etc/passwd', 'etc_passwd'),
        ('  ', 'mission'),
        ('Zürich – Säntis', 'Z_rich_S_ntis'),
        ('x' * 100, 'x' * 64),
    ],
)
def test_sanitize_name(raw, expected):
    assert sanitize_name(raw) == expected


def test_write_atomic_creates_folders_and_replaces(tmp_path):
    p = tmp_path / 'a' / 'b' / 'm.csv'
    write_atomic(p, 'one')
    write_atomic(p, 'two')
    assert p.read_text() == 'two'
    assert [f.name for f in p.parent.iterdir()] == ['m.csv']  # no temp files left behind


def test_captured_waypoint_json(tmp_path):
    p = tmp_path / 'wp.json'
    p.write_text(
        '{"frame_id": "map", "x": 1.0, "y": 2.0, "z": -1.2, '
        '"lat": 47.4, "lon": 8.63, "alt": 480.0}'
    )
    m = read_mission_file(p)
    (wp,) = m.waypoints
    assert (wp.lat, wp.lon, wp.depth, wp.action) == (47.4, 8.63, 1.2, ACTION_PASS)
    p.write_text('{"x": 1}')
    with pytest.raises(MissionFormatError, match='capture_waypoint'):
        read_mission_file(p)


def test_resolve_mission_path(tmp_path):
    (tmp_path / 'up').mkdir()
    (tmp_path / 'up' / 'my_mission.csv').write_text(HEADER + '47,8,1,,,\n')
    dirs = [MISSIONS, tmp_path / 'up']
    assert resolve_mission_path('my_mission', dirs).name == 'my_mission.csv'
    assert resolve_mission_path('pool_mission.csv', dirs) == MISSIONS / 'pool_mission.csv'
    assert (
        resolve_mission_path(str(MISSIONS / 'pool_mission.csv'), [])
        == MISSIONS / 'pool_mission.csv'
    )
    with pytest.raises(MissionFormatError, match='not found'):
        resolve_mission_path('nope', dirs)


def test_mission_planner_csv_roundtrip():
    # Exactly what the Foxglove Mission Planner's missionToCsv() writes
    # (Send to vehicle / Export CSV).
    text = (
        'lat,lon,depth,action,hold_s,delta_z_m\n'
        '# Mission: Goldbach test\n'
        '# Exported from the Foxglove Mission Planner 2026-12-13T00:28:47.755Z\n'
        '# 3 waypoints · standard depth 1.5 m · loop closed (last row returns to the start)\n'
        '# depth = metres below the surface. Start point = launch position (not a row).\n'
        '47.2572000,8.6909000,1.5,pass,,\n'
        '47.2565000,8.6940000,2.0,wait,30,\n'
        '47.2552000,8.6928000,1.5,surface,20,1.5\n'
        '47.2561000,8.6903000,1.5,pass,,\n'
    )
    m = parse_mission_csv(text, name='Goldbach_test')
    assert [(w.action, w.depth, w.hold_s, w.rise_cap_m) for w in m.waypoints] == [
        (ACTION_PASS, 1.5, 0.0, 0.0),
        (ACTION_WAIT, 2.0, 30.0, 0.0),
        (ACTION_SURFACE, 1.5, 20.0, 1.5),
        (ACTION_PASS, 1.5, 0.0, 0.0),
    ]
    enu = waypoints_to_enu(m.waypoints, (47.2561, 8.6903, 480.0))
    assert [round(u, 6) for _, _, u in enu] == [-1.5, -2.0, -1.5, -1.5]
    assert math.hypot(enu[-1][0], enu[-1][1]) < 1e-6  # loop closes at the start (= datum here)

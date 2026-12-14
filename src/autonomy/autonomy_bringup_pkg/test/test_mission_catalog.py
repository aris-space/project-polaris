"""Mission catalog scan (mission_model.scan_missions)."""

import json
import os
import time

from autonomy_bringup_pkg.mission_model import catalog_signature, scan_missions

GOOD = 'lat,lon,depth,action,hold_s,delta_z_m\n47.0,8.0,1.5,pass,,\n47.0001,8.0,2.0,wait,30,\n'


def _write(path, text):
    path.write_text(text, encoding='utf-8')
    return path


def test_lists_valid_invalid_and_capture_json(tmp_path):
    builtin = tmp_path / 'missions'
    up = tmp_path / 'uploads'
    builtin.mkdir()
    up.mkdir()
    _write(builtin / 'b_line.csv', GOOD)
    _write(builtin / 'a_broken.csv', 'lat,lon,depth\n47.0,x,1.0\n')
    _write(builtin / 'default_mission_origin.json', json.dumps({'lat': 47.0, 'lon': 8.0}))
    _write(builtin / 'notes.txt', 'ignored')
    _write(up / 'Goldbach_test.csv', GOOD)
    # format written by capture_waypoint.py
    _write(up / 'cap.json', json.dumps({'frame_id': 'map', 'x': 1.0, 'y': 2.0, 'z': -1.2,
                                        'lat': 47.0, 'lon': 8.0, 'alt': 450.0}))

    entries = scan_missions([(builtin, 'builtin'), (up, 'uploaded')])
    names = [(e.source, e.file) for e in entries]
    assert ('builtin', 'notes.txt') not in names
    assert ('builtin', 'default_mission_origin.json') not in names
    # builtin first, then uploaded, each by name
    assert [n for n in names if n[0] == 'builtin'] == [
        ('builtin', 'a_broken.csv'),
        ('builtin', 'b_line.csv'),
    ]
    broken = next(e for e in entries if e.file == 'a_broken.csv')
    assert broken.mission is None and 'line 2' in broken.error
    line = next(e for e in entries if e.file == 'b_line.csv')
    assert line.mission is not None and len(line.mission.waypoints) == 2 and line.error == ''
    assert line.mission.waypoints[1].hold_s == 30
    cap = next(e for e in entries if e.file == 'cap.json')
    assert cap.source == 'uploaded' and len(cap.mission.waypoints) == 1
    assert abs(cap.mission.waypoints[0].depth - 1.2) < 1e-9
    up_entry = next(e for e in entries if e.file == 'Goldbach_test.csv')
    assert up_entry.source == 'uploaded' and up_entry.name == 'Goldbach_test'


def test_same_file_name_first_dir_wins(tmp_path):
    a, b = tmp_path / 'a', tmp_path / 'b'
    a.mkdir()
    b.mkdir()
    _write(a / 'x.csv', GOOD)
    _write(b / 'x.csv', GOOD)
    entries = scan_missions([(a, 'builtin'), (b, 'uploaded')])
    assert [(e.source, e.file) for e in entries] == [('builtin', 'x.csv')]


def test_missing_dir_and_signature_changes(tmp_path):
    d = tmp_path / 'd'
    assert scan_missions([(d, 'uploaded')]) == []
    d.mkdir()
    s0 = catalog_signature([(d, 'uploaded')])
    _write(d / 'm.csv', GOOD)
    s1 = catalog_signature([(d, 'uploaded')])
    assert s1 != s0
    time.sleep(0.01)
    _write(d / 'm.csv', GOOD + '47.0002,8.0,1.5,pass,,\n')
    assert catalog_signature([(d, 'uploaded')]) != s1


def test_real_package_missions_all_parse():
    here = os.path.join(os.path.dirname(__file__), '..', 'missions')
    entries = scan_missions([(here, 'builtin')])
    assert entries, 'no missions found'
    bad = [(e.file, e.error) for e in entries if e.mission is None]
    assert bad == []

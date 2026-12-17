"""Operator progress line and states (mission_progress.compute / classify_exit)."""

import math

from autonomy_bringup_pkg import mission_progress as mp


def snap(**kw):
    base = dict(
        mission_id='m1',
        mission_name='ice_square',
        total=5,
        transformed=True,
        nav2_active=True,
        armed=True,
        px_mode='GUIDED',
    )
    base.update(kw)
    return mp.Snapshot(**base)


def task(phase, idx, elapsed=0.0, duration=0.0, detail='', age=0.1, mid='m1'):
    return mp.Task(
        phase=phase,
        mission_index=idx,
        follower_index=idx,
        elapsed_s=elapsed,
        duration_s=duration,
        detail=detail,
        mission_id=mid,
        age_s=age,
    )


def test_idle_texts():
    assert mp.compute(snap(nav2_active=False)).text == 'Nav2 inactive: activate it first'
    assert mp.compute(snap(mission_name='')).text == 'No mission loaded'
    p = mp.compute(snap(transformed=False))
    assert p.state == mp.IDLE and 'waiting for the GNSS datum' in p.text
    assert mp.compute(snap()).text == 'Ready: mission ice_square (5 waypoints)'


def test_starting_then_navigating_with_distance():
    run = mp.Run(mode='run')
    p = mp.compute(snap(run=run, armed=False, px_mode='MANUAL'))
    assert p.state == mp.STARTING and p.text == 'Arming + switching to GUIDED…'
    p = mp.compute(snap(run=run))
    assert p.state == mp.STARTING and 'Sending the goal' in p.text
    p = mp.compute(
        snap(run=run, goal_active=True, follower_index=1, distance_m=12.43, distance_age_s=0.5)
    )
    assert p.state == mp.NAVIGATING
    assert p.text == 'Going to waypoint 2 of 5 · 12.4 m' and p.current == 2
    assert abs(p.distance_m - 12.43) < 1e-9
    # stale distance is not shown
    p = mp.compute(
        snap(run=run, goal_active=True, follower_index=1, distance_m=3.0, distance_age_s=10.0)
    )
    assert p.text == 'Going to waypoint 2 of 5' and math.isnan(p.distance_m)


def test_waypoint_phases():
    run = mp.Run(mode='run')
    base = dict(run=run, goal_active=True, follower_index=2)
    cases = [
        (task(mp.PHASE_PAUSE, 2), 'Reached waypoint 3, passing'),
        (task(mp.PHASE_WAIT, 2, 5.2, 30), 'At waypoint 3: waiting 5.2 / 30 s'),
        (
            task(mp.PHASE_RISE, 2, detail='rise cap 3.0 m'),
            'Reached waypoint 3, surfacing (rise cap 3.0 m)',
        ),
        (task(mp.PHASE_HOLD, 2, 12.0, 20), 'At waypoint 3: holding at the ice 12 / 20 s'),
        (task(mp.PHASE_REAPPROACH, 2), 'At waypoint 3: contact lost, re-approaching'),
        (task(mp.PHASE_DESCEND, 2), 'At waypoint 3: descending back to travel depth'),
    ]
    for t, text in cases:
        p = mp.compute(snap(task=t, **base))
        assert p.state == mp.AT_WAYPOINT and p.text == text and p.current == 3, (t.phase, p.text)
        assert p.phase == t.phase
    # a stale or finished task falls back to navigating
    assert mp.compute(snap(task=task(mp.PHASE_HOLD, 2, age=5.0), **base)).state == mp.NAVIGATING
    assert mp.compute(snap(task=task(mp.PHASE_DONE, 2), **base)).state == mp.NAVIGATING


def test_go_to_uses_requested_index_and_matched_waypoint():
    run = mp.Run(mode='go_to', index=4)
    p = mp.compute(
        snap(run=run, goal_active=True, follower_index=0, distance_m=2.0, distance_age_s=0.1)
    )
    assert p.text == 'Going to waypoint 4 (go to) · 2.0 m' and p.current == 4
    p = mp.compute(snap(run=run, goal_active=True, task=task(mp.PHASE_RISE, 3)))
    assert p.text.startswith('Reached waypoint 4, surfacing')
    # task from another mission id is not trusted for the number
    p = mp.compute(snap(run=run, goal_active=True, task=task(mp.PHASE_WAIT, 0, mid='old')))
    assert p.current == 4


def test_stopping_and_outcomes():
    run = mp.Run(mode='run', stop='hold')
    assert mp.compute(snap(run=run, goal_active=True)).state == mp.STOPPING
    run = mp.Run(mode='run', running=False, outcome='finished')
    p = mp.compute(snap(run=run, reached=[1, 2, 4, 5], missed=[3]))
    assert (
        p.state == mp.FINISHED and p.text == 'Mission finished: 4/5 waypoints reached (missed: 3)'
    )
    run = mp.Run(mode='go_to', index=2, running=False, outcome='holding')
    p = mp.compute(snap(run=run))
    assert p.state == mp.HOLDING and p.text.startswith('Holding at waypoint 2') and p.current == 2
    # pilot took over (MANUAL): holding is over -> idle
    assert mp.compute(snap(run=run, px_mode='MANUAL')).state == mp.IDLE
    run = mp.Run(mode='run', running=False, outcome='stopped')
    assert mp.compute(snap(run=run)).state == mp.STOPPED
    run = mp.Run(mode='run', running=False, outcome='aborted')
    assert (
        mp.compute(snap(run=run, armed=False, px_mode='MANUAL')).text
        == 'Aborted: MANUAL, disarmed'
    )
    run = mp.Run(mode='run', running=False, outcome='failed', message='Nav2 not ready; exiting.')
    assert mp.compute(snap(run=run)).text == 'Run failed: Nav2 not ready; exiting.'


def test_external_goal_without_run():
    p = mp.compute(snap(goal_active=True, follower_index=0))
    assert p.state == mp.NAVIGATING and p.text == 'Going to waypoint 1 of 5'


def test_classify_exit():
    assert mp.classify_exit('run', 'abort', 0, []) == ('aborted', '')
    assert mp.classify_exit('run', 'hold', 0, []) == ('stopped', '')
    log = ['>>> Mission stopped by the operator: HOLDING position (armed + GUIDED) <<<']
    assert mp.classify_exit('run', '', 0, log) == ('stopped', '')
    log = [
        '>>> Pilot intervention (mode=MANUAL); canceling mission goal before Nav2 deactivates <<<'
    ]
    assert mp.classify_exit('run', '', 0, log)[0] == 'aborted'
    assert mp.classify_exit('run', '', 1, ['x', 'Nav2 not ready; exiting.', '']) == (
        'failed',
        'Nav2 not ready; exiting.',
    )
    assert mp.classify_exit('go_to', '', 0, ['>>> Arrived. HOLDING on station <<<']) == (
        'holding',
        '',
    )
    assert mp.classify_exit('run', '', 0, ['>>> Mission complete <<<']) == ('finished', '')
    assert (
        mp.classify_exit('go_to', '', 0, ['>>> Goal failed; disarm + MANUAL <<<'])[0] == 'failed'
    )

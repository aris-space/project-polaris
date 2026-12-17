"""A local-EKF speed trip ends the mission in MANUAL but must never disarm the vehicle."""
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from autonomy_bringup_pkg import WGS84_mission_starter as ms
from autonomy_bringup_pkg.mission_progress import classify_exit
from autonomy_bringup_pkg.pixhawk_ready_wait import PixhawkState, make_extnav_callback
import pytest
from std_msgs.msg import String


class _Future:
    def __init__(self, result=None):
        self._r = result

    def done(self):
        return self._r is not None

    def result(self):
        return self._r


class _Goal:
    """Goal handle whose result arrives once it was canceled."""

    accepted = True
    goal_id = SimpleNamespace(uuid=[0] * 16)

    def __init__(self, end_status, missed=()):
        self.status = GoalStatus.STATUS_EXECUTING
        self.future = _Future()
        self._end = SimpleNamespace(
            status=end_status, result=SimpleNamespace(missed_waypoints=list(missed)))

    def get_result_async(self):
        return self.future

    def cancel_goal_async(self):
        self.future._r = self._end


class _Executor:
    """Calls on_spin instead of processing callbacks."""

    def __init__(self, on_spin):
        self.on_spin = on_spin

    def spin_once(self, timeout_sec=None):
        self.on_spin()

    def spin_until_future_complete(self, future, timeout_sec=None):
        pass


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg.data)


def _run(monkeypatch, on_spin, goal, hb):
    monkeypatch.setattr(ms.rclpy, 'ok', lambda: True)
    client = SimpleNamespace(
        server_is_ready=lambda: True, send_goal_async=lambda *a, **k: _Future(goal))
    arm, mode = _Pub(), _Pub()
    res = ms.send_goal(_Executor(on_spin), client, None, None, mode, arm, hb_state=hb)
    return res, arm


def _hb():
    return PixhawkState(mode='GUIDED', armed=True)


@pytest.mark.parametrize('status,missed', [
    (GoalStatus.STATUS_CANCELED, ()), (GoalStatus.STATUS_ABORTED, ()),
    (GoalStatus.STATUS_SUCCEEDED, (2,))])
def test_trip_is_reported_whatever_nav2_says(monkeypatch, status, missed):
    hb = _hb()
    cb = make_extnav_callback(hb)
    res, arm = _run(monkeypatch, lambda: cb(String(data='{"speed_tripped": true}')),
                    _Goal(status, missed), hb)
    assert res == ms.SendGoalResult.TRIPPED
    assert arm.sent == []


def test_pilot_intervention_is_unchanged(monkeypatch):
    hb = _hb()
    res, _ = _run(monkeypatch, lambda: setattr(hb, 'mode', 'MANUAL'),
                  _Goal(GoalStatus.STATUS_CANCELED), hb)
    assert res == ms.SendGoalResult.CANCELED


def test_an_old_trip_does_not_count(monkeypatch):
    hb = _hb()
    hb.speed_tripped = True
    res, _ = _run(monkeypatch, lambda: setattr(hb, 'mode', 'MANUAL'),
                  _Goal(GoalStatus.STATUS_CANCELED), hb)
    assert res == ms.SendGoalResult.CANCELED


def test_extnav_callback_ignores_other_content():
    hb = _hb()
    cb = make_extnav_callback(hb)
    for data in ('', 'x', '[]', '{}', '{"speed_tripped": false}'):
        cb(String(data=data))
    assert not hb.speed_tripped


def test_classify_exit():
    log = [f'>>> {ms.SPEED_TRIP_TEXT}: mission ended, MANUAL, still ARMED. <<<']
    for mode in ('run', 'go_to'):
        assert classify_exit(mode, '', 0, log) == (
            'aborted', 'local EKF speed implausible: MANUAL, still armed')
    assert classify_exit('run', 'abort', 0, log)[0] == 'aborted'

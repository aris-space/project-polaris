"""Bridge reaction to an implausible local EKF speed (real gate methods on a stub node)."""
from types import SimpleNamespace

from ekf_localization_pkg.speed_gate import SpeedGate
from mavlink_bridge import ros2_receiver as rr
from nav_msgs.msg import Odometry
import pytest

DT = 1.0 / 30.0


class _Log:
    def __getattr__(self, _name):
        return lambda *a, **k: None


class Bridge:
    _extnav_gate = rr.MavlinkBridgeReceiver._extnav_gate
    _update_speed_gate = rr.MavlinkBridgeReceiver._update_speed_gate
    _leave_guided_on_trip = rr.MavlinkBridgeReceiver._leave_guided_on_trip

    def __init__(self, guided_armed):
        self.params = dict(
            local_max_speed_mps=3.0, local_speed_trip_after_s=0.5,
            local_speed_recover_after_s=2.0, extnav_settle_tol_deg=2.0,
            extnav_settle_time_s=1.0, extnav_settle_timeout_s=10.0,
            extnav_require_heading_calibration=False)
        self._speed_gate = SpeedGate()
        self._file_logger = _Log()
        self._fc_guided_armed = guided_armed
        self._trip_manual_pending = False
        self._odom_last_rx = self._odom_first_rx = self._settle_since = None
        self._odom_reset_counter = 0
        self._extnav_settled = self._extnav_forwarding = False
        self._extnav_block_reason = ''
        self._imu_corr_yaw = None
        self.events = []
        self._abort_task_pub = SimpleNamespace(
            publish=lambda m: self.events.append('abort_task'))
        self.t = 0.0

    def get_parameter(self, name):
        return SimpleNamespace(value=self.params[name])

    def get_logger(self):
        return _Log()

    def _yaw_of(self, _q):
        return 0.0

    def _publish_extnav_status(self):
        self.events.append(f'status tripped={self._speed_gate.tripped}')

    def mode_selection_cb(self, msg):
        self.events.append(msg.data)

    def feed(self, speed, seconds):
        """30 Hz odometry; return the list of gate decisions."""
        out = []
        for _ in range(int(round(seconds / DT))):
            self.t += DT
            rr.time.now = self.t
            self._imu_corr_yaw = (0.0, self.t)
            m = Odometry()
            m.header.stamp.sec = int(self.t)
            m.header.stamp.nanosec = int((self.t % 1.0) * 1e9)
            m.twist.twist.linear.x = speed
            out.append(self._extnav_gate(m))
        return out


@pytest.fixture(autouse=True)
def fake_time(monkeypatch):
    clock = SimpleNamespace(now=0.0)
    clock.monotonic = lambda: clock.now
    monkeypatch.setattr(rr, 'time', clock)


def test_never_forwards_a_bad_start_even_after_the_settle_timeout():
    b = Bridge(guided_armed=False)
    assert not any(b.feed(1300.0, 15.0))
    assert b._speed_gate.tripped
    assert 'MANUAL' not in b.events


def test_spike_only_drops_its_own_samples():
    b = Bridge(guided_armed=True)
    b.feed(0.4, 3.0)
    assert not any(b.feed(3.67, 0.15))
    assert all(b.feed(0.4, 1.0))
    assert b.events == [] and b._odom_reset_counter == 0


def test_trip_in_guided_reports_first_then_manual():
    b = Bridge(guided_armed=True)
    assert b.feed(0.4, 3.0)[-1]
    assert not any(b.feed(40.0, 2.0))
    assert b.events == ['status tripped=True', 'abort_task', 'MANUAL']


def test_manual_is_repeated_until_the_heartbeat_confirms():
    b = Bridge(guided_armed=True)
    b.feed(0.4, 3.0)
    b.feed(40.0, 1.0)
    b.feed(0.4, 3.0)                     # recovered, but GUIDED still reported
    b._leave_guided_on_trip()
    assert b.events.count('MANUAL') == 2
    b._fc_guided_armed = False
    b._leave_guided_on_trip()
    b._fc_guided_armed = True            # the pilot's own choice after recovery
    b._leave_guided_on_trip()
    assert b.events.count('MANUAL') == 2


def test_recovery_resumes_with_a_new_reset_counter():
    b = Bridge(guided_armed=False)
    b.feed(0.4, 3.0)
    b.feed(40.0, 1.0)
    out = b.feed(0.4, 3.0)
    assert not any(out[:50]) and out[-1]
    assert b._odom_reset_counter == 1

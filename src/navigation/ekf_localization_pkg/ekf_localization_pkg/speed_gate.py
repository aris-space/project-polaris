"""
Plausibility gate for the speed reported by the local EKF (pure Python, no ROS dependency).

Why: on 2026-12-16 a bad pressure depth made the local EKF report 40 m/s (a second run: 1300 m/s).
The GNSS datum locked on it, the global EKF started 487 m off and the Pixhawk was fed the false
velocity. Whatever the cause, such a state must not be used.

Used by gnss_datum_watchdog (no datum lock), mavlink_bridge ros2_receiver (no external nav, leave
GUIDED) and ekf_ready (status).

- A sample is over the limit if |v| > max_speed or not finite. update() returns False for it.
- tripped: over the limit for trip_after_s. Good samples in between only end the excursion once
  they last trip_after_s themselves, so a speed that flickers around the limit still trips.
- healthy: within the limit for recover_after_s without a break. Also needed at start-up and to
  leave the tripped state. A spike shorter than trip_after_s does not end it.

max_speed <= 0 disables the gate (every sample ok, healthy at once).
"""

import math

DEFAULT_MAX_SPEED_MPS = 3.0
DEFAULT_TRIP_AFTER_S = 0.5
DEFAULT_RECOVER_AFTER_S = 2.0

# A gap longer than this between two samples restarts the timers (not the tripped state).
_MAX_GAP_S = 1.0


class SpeedGate:

    def __init__(self, max_speed=DEFAULT_MAX_SPEED_MPS, trip_after_s=DEFAULT_TRIP_AFTER_S,
                 recover_after_s=DEFAULT_RECOVER_AFTER_S):
        self.max_speed = float(max_speed)
        self.trip_after_s = float(trip_after_s)
        self.recover_after_s = float(recover_after_s)
        self.n_trips = 0
        self.reset()

    def reset(self):
        """Forget the state (EKF restarted). n_trips keeps counting."""
        self.healthy = False
        self.tripped = False
        self.speed = None        # |v| of the last sample [m/s]
        self._last_t = None
        self._bad_since = None
        self._good_since = None

    def update(self, v, t):
        """Feed v=(vx, vy, vz) [m/s] at time t [s]; True if this sample may be used."""
        t = float(t)
        self.speed = math.sqrt(sum(float(x) * float(x) for x in v))
        if self._last_t is not None and not 0.0 <= t - self._last_t <= _MAX_GAP_S:
            self._bad_since = None
            self._good_since = None
        self._last_t = t

        if self.max_speed <= 0.0:
            self.healthy, self.tripped = True, False
            return True

        if not math.isfinite(self.speed) or self.speed > self.max_speed:
            self._good_since = None
            if self._bad_since is None:
                self._bad_since = t
            if not self.tripped and t - self._bad_since >= self.trip_after_s:
                self.tripped = True
                self.healthy = False
                self.n_trips += 1
            return False

        if self._good_since is None:
            self._good_since = t
        good_s = t - self._good_since
        if good_s >= self.trip_after_s:
            self._bad_since = None
        if not self.healthy and good_s >= self.recover_after_s:
            self.healthy = True
            self.tripped = False
        return True

    @property
    def reason(self):
        """Why the speed is not usable ('' if healthy)."""
        if self.healthy:
            return ""
        if self.speed is None:
            return "no local EKF speed yet"
        if self.tripped:
            return (f"local EKF speed implausible (now {self.speed:.1f} m/s, "
                    f"limit {self.max_speed:.1f} m/s)")
        return f"local EKF speed not yet plausible for {self.recover_after_s:.1f} s"

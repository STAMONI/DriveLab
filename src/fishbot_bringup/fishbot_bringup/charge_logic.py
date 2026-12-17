"""
Charging-triggered relocalization state machine (no ROS imports).

The robot is parked in a known dock every time it charges.  That fixed,
well-known pose is the cheapest way to clear accumulated localization drift:
while charging (and therefore stationary) we can safely overwrite the AMCL
filter with the dock pose and let it converge on live scans, without ever
sending a velocity command.

The state machine is kept free of rclpy so it can be unit tested with plain
timestamps:

    waiting  -> charging detected for ``min_charge_seconds`` -> seeding
    seeding  -> publish the dock pose, ask AMCL for no-motion updates,
                wait until ``/amcl_pose`` stays inside the tolerance
    seeding  -> ``converged`` or ``timeout`` (optional ``global`` fallback)
    done     -> waits until charging ends and the cooldown expires

Events returned by :meth:`ChargeRelocalizer.tick` are plain strings:

* ``set_pose``  publish the dock pose on ``/initialpose``
* ``nomotion``  call ``/request_nomotion_update`` once
* ``global``    call ``/reinitialize_global_localization`` once
* ``converged`` the filter settled on the dock pose
* ``timeout``   the filter did not settle in time
"""

import math

WAITING = 'waiting'
SEEDING = 'seeding'
DONE = 'done'

TWO_PI = 2.0 * math.pi


def angle_diff(a, b):
    """Smallest signed difference ``a - b`` wrapped into ``[-pi, pi]``."""
    return (a - b + math.pi) % TWO_PI - math.pi


class ChargeRelocalizer:
    """Decide when and how to relocalize from the charging dock pose."""

    def __init__(self, charge_status=1, min_charge_seconds=3.0,
                 speed_epsilon=0.02, dock=(0.0, 0.0, 0.0),
                 tolerance_xy=0.12, tolerance_yaw=0.18, stable_samples=3,
                 timeout=15.0, nomotion_interval=1.0, nomotion_max_updates=20,
                 fallback_global=False, cooldown_seconds=30.0,
                 require_stationary=True):
        if min_charge_seconds < 0 or timeout <= 0:
            raise ValueError('Need min_charge_seconds >= 0 and timeout > 0')
        if speed_epsilon < 0 or stable_samples < 1:
            raise ValueError('Need speed_epsilon >= 0 and stable_samples >= 1')
        if tolerance_xy <= 0 or tolerance_yaw <= 0:
            raise ValueError('Need positive pose tolerances')
        if nomotion_interval < 0.2 or nomotion_max_updates < 1:
            raise ValueError('Need nomotion_interval >= 0.2 and max updates >= 1')
        if cooldown_seconds < 0:
            raise ValueError('Need cooldown_seconds >= 0')
        self.charge_status = int(charge_status)
        self.min_charge_seconds = float(min_charge_seconds)
        self.speed_epsilon = float(speed_epsilon)
        self.dock = (float(dock[0]), float(dock[1]), float(dock[2]))
        self.tolerance_xy = float(tolerance_xy)
        self.tolerance_yaw = float(tolerance_yaw)
        self.stable_samples = int(stable_samples)
        self.timeout = float(timeout)
        self.nomotion_interval = float(nomotion_interval)
        self.nomotion_max_updates = int(nomotion_max_updates)
        self.fallback_global = bool(fallback_global)
        self.cooldown_seconds = float(cooldown_seconds)
        self.require_stationary = bool(require_stationary)

        self.state = WAITING
        self.charging = False
        self.charging_since = None
        self.speed = None
        self.speed_at = None
        self.pose = None
        self.pose_at = None
        self.forced = False
        self.seed_at = None
        self.deadline = None
        self.next_nomotion = 0.0
        self.nomotion_count = 0
        self.stable = 0
        self.global_sent = False
        self.cooldown_until = 0.0
        self.last_failure = None

    def on_battery(self, now, status):
        """Feed one ``sensor_msgs/BatteryState`` power supply status."""
        status = int(status)
        charging = status == self.charge_status
        if charging and not self.charging:
            self.charging_since = now
        if not charging and self.charging:
            self.charging_since = None
        self.charging = charging
        # Losing the charge ends the session: the next charge may relocalize.
        if not charging and self.state == DONE:
            self.state = WAITING
            self.forced = False
            self.cooldown_until = now + self.cooldown_seconds

    def on_odom(self, now, speed):
        """Feed the current planar speed (m/s) from ``/odom``."""
        self.speed = abs(float(speed))
        self.speed_at = now

    def on_amcl_pose(self, now, x, y, yaw):
        """Feed the latest ``/amcl_pose`` in the map frame."""
        self.pose = (float(x), float(y), float(yaw))
        self.pose_at = now

    def trigger(self, now):
        """Manual relocalization request (service call or operator button)."""
        if self.state != WAITING:
            return False
        self.forced = True
        return True

    def _stationary(self, now):
        if not self.require_stationary:
            return True
        if self.speed is None or self.speed_at is None:
            return False
        return (now - self.speed_at <= 2.0 and self.speed <= self.speed_epsilon)

    def _ready(self, now):
        if self.state != WAITING or now < self.cooldown_until:
            return False
        if self.forced:
            return self._stationary(now)
        if not self.charging or self.charging_since is None:
            return False
        if now - self.charging_since < self.min_charge_seconds:
            return False
        return self._stationary(now)

    def _start(self, now):
        self.state = SEEDING
        self.forced = False
        self.seed_at = now
        self.deadline = now + self.timeout
        self.next_nomotion = now
        self.nomotion_count = 0
        self.stable = 0
        self.global_sent = False
        self.last_failure = None
        return ['set_pose']

    def _finish(self, now, event):
        self.state = DONE
        self.cooldown_until = now + self.cooldown_seconds
        if event == 'timeout':
            self.last_failure = 'timeout'
        return [event]

    def _pose_ok(self, now):
        if self.pose is None or self.pose_at is None or now - self.pose_at > 2.0:
            return False
        x, y, yaw = self.pose
        dx = x - self.dock[0]
        dy = y - self.dock[1]
        return (math.hypot(dx, dy) <= self.tolerance_xy and
                abs(angle_diff(yaw, self.dock[2])) <= self.tolerance_yaw)

    def tick(self, now):
        """Advance the machine and return the events to apply now."""
        events = []
        if self.state == WAITING:
            if self._ready(now):
                events = self._start(now)
            return events
        if self.state != SEEDING:
            return events
        if self._pose_ok(now):
            self.stable += 1
            if self.stable >= self.stable_samples:
                return self._finish(now, 'converged')
        else:
            self.stable = 0
        if now >= self.deadline or self.nomotion_count >= self.nomotion_max_updates:
            if self.fallback_global and not self.global_sent:
                self.global_sent = True
                self.deadline = now + self.timeout
                self.nomotion_count = 0
                return ['global']
            return self._finish(now, 'timeout')
        if now >= self.next_nomotion:
            self.nomotion_count += 1
            self.next_nomotion = now + self.nomotion_interval
            events.append('nomotion')
        return events

    def dock_pose(self):
        """Return the dock pose as ``(x, y, yaw)`` in the map frame."""
        return self.dock

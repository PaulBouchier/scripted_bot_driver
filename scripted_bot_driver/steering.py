"""
Steering laws and heading estimation for the scripted_bot movers.

This module is pure Python (no rclpy) so it can be unit tested and used by any mover.
"""

import math

# bang-bang steering zones (the original DriveWaypoints behavior)
dead_zone = math.pi / 90            # +/- this disables angular rotation
angular_control_zone = math.pi / 6  # inside this, use low_rot_speed; outside use rot_speed


def normalize(angle):
    """Wrap an angle to [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def bang_bang_steer(bearing, rot_speed, low_rot_speed):
    """Return the original two-level turn rate for a bearing error (rad)."""
    if bearing > angular_control_zone:
        return rot_speed
    elif bearing > dead_zone:
        return low_rot_speed
    elif bearing < -angular_control_zone:
        return -rot_speed
    elif bearing < -dead_zone:
        return -low_rot_speed
    return 0.0


def proportional_steer(bearing, yaw_rate, kp, kd, max_rot):
    """
    Return a turn rate proportional to bearing error, damped by measured yaw rate.

    bearing: heading error to the target, rad (positive = target is to the left)
    yaw_rate: measured yaw rate, rad/s (e.g. odom twist.angular.z, which comes from the gyro)
    kp: proportional gain, 1/s
    kd: yaw-rate damping gain, s
    max_rot: turn-rate limit, rad/s
    """
    angular = kp * bearing - kd * yaw_rate
    return max(-max_rot, min(max_rot, angular))


class HeadingEstimator:
    """
    Estimate map-frame heading from the low-latency odom yaw plus a slowly filtered offset.

    The offset (map heading - odom yaw) is learned from the map heading, which on a GPS robot
    is a laggy, noisy course-over-ground. It is only updated while driving forward and
    straight, after the motion has been steady for settle_time, so GPS lag and antenna-offset
    effects don't matter. Outliers (e.g. GPS position jumps) are rejected; if the offset
    keeps disagreeing for reseed_time of steady driving it is re-seeded.
    """

    def __init__(self, offset_tau=3.0, min_speed=0.08, max_yaw_rate=0.1,
                 settle_time=1.0, outlier_rad=0.35, reseed_time=2.0):
        """Set filter time constant (s) and gating thresholds (m/s, rad/s, s, rad, s)."""
        self.offset_tau = offset_tau
        self.min_speed = min_speed
        self.max_yaw_rate = max_yaw_rate
        self.settle_time = settle_time
        self.outlier_rad = outlier_rad
        self.reseed_time = reseed_time

        self.offset = 0.0
        self.valid = False
        self.reseeds = 0
        self._last_t = None
        self._steady_time = 0.0
        self._rejected_time = 0.0

    def update(self, map_heading, odom_yaw, linear_speed, yaw_rate, now):
        """Feed one sample. now is a time in seconds; repeated calls at one time are harmless."""
        if self._last_t is None:
            self._last_t = now
            return
        dt = min(max(now - self._last_t, 0.0), 0.5)
        self._last_t = now
        if dt == 0.0:
            return

        if linear_speed < self.min_speed or abs(yaw_rate) > self.max_yaw_rate:
            self._steady_time = 0.0
            return
        self._steady_time += dt
        if self._steady_time < self.settle_time:
            return

        raw = normalize(map_heading - odom_yaw)
        if not self.valid:
            self.offset = raw
            self.valid = True
            self._rejected_time = 0.0
            return

        innovation = normalize(raw - self.offset)
        if abs(innovation) > self.outlier_rad:
            self._rejected_time += dt
            if self._rejected_time >= self.reseed_time:
                self.offset = raw
                self.reseeds += 1
                self._rejected_time = 0.0
            return

        self._rejected_time = 0.0
        alpha = dt / (self.offset_tau + dt)
        self.offset = normalize(self.offset + alpha * innovation)

    def heading(self, odom_yaw, map_heading):
        """Return fused map-frame heading, or map_heading until the offset is learned."""
        if self.valid:
            return normalize(odom_yaw + self.offset)
        return map_heading

"""Tests for steering.py: steering laws, heading estimator, and a closed-loop snaking sim."""

from collections import deque
import math

from scripted_bot_driver.steering import (
    bang_bang_steer, HeadingEstimator, normalize, proportional_steer)


# ---------- steering laws ----------

def test_bang_bang_matches_original_zones():
    assert bang_bang_steer(0.0, 0.6, 0.3) == 0.0
    assert bang_bang_steer(math.radians(1), 0.6, 0.3) == 0.0       # inside 2 deg dead zone
    assert bang_bang_steer(math.radians(10), 0.6, 0.3) == 0.3
    assert bang_bang_steer(math.radians(-10), 0.6, 0.3) == -0.3
    assert bang_bang_steer(math.radians(45), 0.6, 0.3) == 0.6
    assert bang_bang_steer(math.radians(-45), 0.6, 0.3) == -0.6


def test_proportional_sign_gain_and_clamp():
    assert math.isclose(proportional_steer(0.1, 0.0, 0.6, 0.0, 0.6), 0.06)
    assert math.isclose(proportional_steer(-0.1, 0.0, 0.6, 0.0, 0.6), -0.06)
    assert proportional_steer(3.0, 0.0, 0.6, 0.0, 0.6) == 0.6
    assert proportional_steer(-3.0, 0.0, 0.6, 0.0, 0.6) == -0.6


def test_proportional_damping_opposes_yaw_rate():
    assert proportional_steer(0.0, 0.5, 0.6, 0.2, 0.6) < 0.0
    assert proportional_steer(0.0, -0.5, 0.6, 0.2, 0.6) > 0.0


# ---------- heading estimator ----------

def feed(est, map_heading, odom_yaw, speed, yaw_rate, t0, seconds, dt=0.1):
    t = t0
    for _ in range(int(round(seconds / dt))):
        t += dt
        est.update(map_heading, odom_yaw, speed, yaw_rate, t)
    return t


def test_estimator_seeds_after_settling_and_returns_map_until_then():
    est = HeadingEstimator()
    assert est.heading(0.2, 1.0) == 1.0
    t = feed(est, 1.0, 0.2, 0.2, 0.0, 0.0, 0.5)
    assert not est.valid
    feed(est, 1.0, 0.2, 0.2, 0.0, t, 1.0)
    assert est.valid
    assert math.isclose(est.offset, 0.8, abs_tol=1e-9)
    assert math.isclose(est.heading(0.5, 0.0), 1.3, abs_tol=1e-9)


def test_estimator_ignores_turning_stopped_and_reversing():
    for speed, yaw_rate in ((0.2, 0.3), (0.0, 0.0), (-0.2, 0.0)):
        est = HeadingEstimator()
        feed(est, 1.0, 0.2, speed, yaw_rate, 0.0, 5.0)
        assert not est.valid


def test_estimator_rejects_outlier_then_reseeds_if_persistent():
    est = HeadingEstimator(outlier_rad=0.35, reseed_time=2.0)
    t = feed(est, 1.0, 0.0, 0.2, 0.0, 0.0, 3.0)
    assert math.isclose(est.offset, 1.0, abs_tol=1e-6)
    # a 1 s GPS glitch is ignored
    t = feed(est, 2.0, 0.0, 0.2, 0.0, t, 1.0)
    assert math.isclose(est.offset, 1.0, abs_tol=1e-6)
    # a persistent disagreement re-seeds
    feed(est, 2.0, 0.0, 0.2, 0.0, t, 2.5)
    assert est.reseeds == 1
    assert math.isclose(est.offset, 2.0, abs_tol=1e-6)


def test_estimator_filters_and_wraps_at_pi():
    est = HeadingEstimator(offset_tau=1.0)
    t = feed(est, math.pi - 0.05, 0.0, 0.2, 0.0, 0.0, 2.0)
    # map heading wraps across +/-pi; offset should move smoothly, not jump by 2*pi
    feed(est, -math.pi + 0.05, 0.0, 0.2, 0.0, t, 10.0)
    assert abs(normalize(est.offset - (-math.pi + 0.05))) < 0.01


def test_repeated_calls_at_same_time_are_harmless():
    est = HeadingEstimator()
    t = feed(est, 1.0, 0.0, 0.2, 0.0, 0.0, 2.0)
    before = est.offset
    for _ in range(50):
        est.update(1.3, 0.0, 0.2, 0.0, t)
    assert est.offset == before


# ---------- closed-loop sim reproducing the Mowberry snaking ----------

def simulate(mode, source, duration=60.0, odom_offset=2.0):
    """
    Unicycle at 0.2 m/s driving toward a far target, with the delays measured on Mowberry.

    Base: 0.3 s transport delay plus 0.2 s first-order lag from commanded to actual turn
    rate (~0.5 s total). map heading: GPS course over the last 1 s (~0.4-0.5 s lag).
    odom yaw: true heading plus a constant offset. Controller at 10 Hz with the
    MoveParent slew limit. Returns true heading samples (rad) from the last 20 s and the
    heading estimator.
    """
    dt, ctrl_period = 0.01, 0.1
    v, rot_speed, low_rot_speed, slew = 0.2, 0.6, 0.314, 0.6 * 3 / 10
    target = (100.0, 0.0)
    x, y, theta, omega = 0.0, 0.0, 0.5, 0.0
    cmd = 0.0
    delay = deque([0.0] * int(0.3 / dt))
    fixes = deque(maxlen=11)                  # 10 Hz GPS positions, 1 s window
    map_heading = theta
    est = HeadingEstimator()
    headings = []
    steps_per_ctrl = int(round(ctrl_period / dt))
    for i in range(int(duration / dt)):
        t = i * dt
        if i % steps_per_ctrl == 0:
            fixes.append((x, y))
            if len(fixes) > 1:
                dx, dy = x - fixes[0][0], y - fixes[0][1]
                if math.hypot(dx, dy) > 0.01:
                    map_heading = math.atan2(dy, dx)
            odom_yaw = normalize(theta + odom_offset)
            est.update(map_heading, odom_yaw, v, omega, t)
            heading = est.heading(odom_yaw, map_heading) if source == 'odom_fused' else map_heading
            bearing = normalize(math.atan2(target[1] - y, target[0] - x) - heading)
            if mode == 'bang_bang':
                want = bang_bang_steer(bearing, rot_speed, low_rot_speed)
            else:
                want = proportional_steer(bearing, omega, 0.6, 0.0, rot_speed)
            cmd += max(-slew, min(slew, want - cmd))
        delay.append(cmd)
        omega += (delay.popleft() - omega) * dt / 0.2
        theta = normalize(theta + omega * dt)
        x += v * math.cos(theta) * dt
        y += v * math.sin(theta) * dt
        if t > duration - 20.0:
            headings.append(theta)
    return headings, est


def peak_to_peak_deg(samples):
    return math.degrees(max(samples) - min(samples))


def test_sim_bang_bang_with_gps_heading_snakes():
    headings, _ = simulate('bang_bang', 'map')
    assert peak_to_peak_deg(headings) > 20.0


def test_sim_proportional_with_fused_heading_settles():
    headings, est = simulate('proportional', 'odom_fused', odom_offset=2.0)
    assert peak_to_peak_deg(headings) < 3.0
    assert est.valid
    assert abs(normalize(est.offset + 2.0)) < math.radians(2)   # learned map - odom = -2 rad

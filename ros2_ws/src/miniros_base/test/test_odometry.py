import math

import pytest

from miniros_base.odometry import DiffDriveOdometry

R, B, TPR = 0.08, 0.195, 2900
M_PER_TICK = 2 * math.pi * R / TPR


def make():
    return DiffDriveOdometry(R, B, TPR, velocity_window=0.1)


def drive(odo, left_speed, right_speed, seconds, start_ms=0, start_l=0, start_r=0):
    """Feed 50 Hz frames for constant wheel speeds (m/s); returns final ms, ticks."""
    ms, tl, tr = start_ms, float(start_l), float(start_r)
    odo.update(ms, int(round(tl)), int(round(tr)))
    for _ in range(int(seconds * 50)):
        ms += 20
        tl += left_speed * 0.02 / M_PER_TICK
        tr += right_speed * 0.02 / M_PER_TICK
        odo.update(ms, int(round(tl)), int(round(tr)))
    return ms, int(round(tl)), int(round(tr))


def test_straight_line():
    odo = make()
    drive(odo, 0.1, 0.1, 2.0)
    s = odo.state
    assert s.x == pytest.approx(0.2, abs=0.002)
    assert s.y == pytest.approx(0.0, abs=1e-6)
    assert s.theta == pytest.approx(0.0, abs=1e-6)
    assert s.v == pytest.approx(0.1, abs=0.003)
    assert s.w == pytest.approx(0.0, abs=0.02)


def test_rotate_in_place_left():
    odo = make()
    w = 1.0
    wheel = w * B / 2
    drive(odo, -wheel, wheel, math.pi / 2)      # quarter turn
    s = odo.state
    assert s.theta == pytest.approx(math.pi / 2, abs=0.01)
    assert math.hypot(s.x, s.y) < 0.001
    assert s.w == pytest.approx(1.0, abs=0.03)
    assert s.v == pytest.approx(0.0, abs=0.003)


def test_quarter_circle_arc():
    # v = 0.1, w = 0.5 -> radius 0.2 m; quarter turn ends at (0.2, 0.2)
    odo = make()
    v, w = 0.1, 0.5
    drive(odo, v - w * B / 2, v + w * B / 2, (math.pi / 2) / w)
    s = odo.state
    assert s.x == pytest.approx(0.2, abs=0.003)
    assert s.y == pytest.approx(0.2, abs=0.003)
    assert s.theta == pytest.approx(math.pi / 2, abs=0.01)


def test_theta_wraps():
    odo = make()
    wheel = 1.0 * B / 2
    drive(odo, -wheel, wheel, 1.5 * math.pi)    # 270 deg left = -90 deg
    assert odo.state.theta == pytest.approx(-math.pi / 2, abs=0.02)


def test_esp32_restart_keeps_pose():
    odo = make()
    ms, tl, tr = drive(odo, 0.1, 0.1, 1.0, start_ms=5000)
    x_before = odo.state.x
    angle_before = odo.state.left_angle
    # ESP32 reboots: clock and counters start again from zero
    odo.update(10, 0, 0)
    assert odo.resets == 1
    assert odo.state.x == pytest.approx(x_before)
    assert odo.state.left_angle == pytest.approx(angle_before)
    drive(odo, 0.1, 0.1, 1.0, start_ms=10)
    assert odo.state.x == pytest.approx(x_before + 0.1, abs=0.002)


def test_reset_pose():
    odo = make()
    drive(odo, 0.1, 0.1, 1.0)
    odo.reset_pose()
    assert (odo.state.x, odo.state.y, odo.state.theta) == (0.0, 0.0, 0.0)


def test_invalid_geometry_rejected():
    with pytest.raises(ValueError):
        DiffDriveOdometry(0.0, B, TPR)

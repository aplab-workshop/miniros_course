"""Differential-drive wheel odometry from encoder ticks (no ROS dependency).

Input : ESP32 timestamp (ms) and cumulative left/right ticks (ODO frame)
Output: pose (x, y, theta) in the odom frame and body velocity (v, w)

* Pose: each frame's tick deltas are integrated with the midpoint
  (2nd order Runge-Kutta) rule.
* Velocity: tick difference over a short sliding window (default 0.1 s).
  A single 20 ms frame holds only ~11 ticks at 0.1 m/s, so one-frame
  speeds are noisy.
* The ESP32 clock is used for dt, so USB/OS jitter does not affect speed.
* If the ESP32 restarts (clock goes backwards or ticks jump back to ~0),
  the reference is reset and the pose is kept, so it does not jump.

Geometry (wheel_radius, wheel_base, ticks_per_rev) comes from base.yaml.
"""

import math
from collections import deque
from dataclasses import dataclass


@dataclass
class OdomState:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    v: float = 0.0          # m/s, forward
    w: float = 0.0          # rad/s, counter-clockwise
    left_angle: float = 0.0   # wheel joint angles (rad), for /joint_states
    right_angle: float = 0.0
    left_speed: float = 0.0   # wheel joint speeds (rad/s)
    right_speed: float = 0.0


class DiffDriveOdometry:

    def __init__(self, wheel_radius: float, wheel_base: float, ticks_per_rev: int,
                 velocity_window: float = 0.1, max_gap: float = 0.5):
        if wheel_radius <= 0 or wheel_base <= 0 or ticks_per_rev <= 0:
            raise ValueError('wheel_radius, wheel_base and ticks_per_rev must be > 0')
        self.wheel_radius = wheel_radius
        self.wheel_base = wheel_base
        self.ticks_per_rev = ticks_per_rev
        self.rad_per_tick = 2.0 * math.pi / ticks_per_rev
        self.m_per_tick = self.rad_per_tick * wheel_radius
        self.velocity_window = velocity_window
        self.max_gap = max_gap
        self.state = OdomState()
        self._last = None           # (ms, ticks_l, ticks_r)
        self._history = deque()     # (ms, ticks_l, ticks_r) for the velocity window
        self._tick_offset_l = 0     # keeps joint angles continuous over restarts
        self._tick_offset_r = 0
        self.resets = 0             # number of ESP32 restarts detected

    def reset_pose(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0):
        self.state.x, self.state.y, self.state.theta = x, y, theta

    def update(self, ms: int, ticks_l: int, ticks_r: int) -> OdomState:
        s = self.state
        if self._last is None:
            self._start(ms, ticks_l, ticks_r)
            return s

        last_ms, last_l, last_r = self._last
        dt = (ms - last_ms) / 1000.0
        dl_ticks = ticks_l - last_l
        dr_ticks = ticks_r - last_r

        # ESP32 restart: clock went back, or both counters fell back near zero
        restarted = dt < 0 or (abs(ticks_l) < 50 and abs(ticks_r) < 50 and
                               (abs(dl_ticks) > 1000 or abs(dr_ticks) > 1000))
        if restarted:
            self.resets += 1
            self._tick_offset_l += last_l
            self._tick_offset_r += last_r
            self._start(ms, ticks_l, ticks_r)
            return s
        if dt == 0:
            return s

        # --- pose: midpoint integration ---
        dl = dl_ticks * self.m_per_tick
        dr = dr_ticks * self.m_per_tick
        ds = 0.5 * (dl + dr)
        dtheta = (dr - dl) / self.wheel_base
        mid = s.theta + 0.5 * dtheta
        s.x += ds * math.cos(mid)
        s.y += ds * math.sin(mid)
        s.theta = math.atan2(math.sin(s.theta + dtheta), math.cos(s.theta + dtheta))

        # --- velocity over a sliding window ---
        if dt > self.max_gap:
            self._history.clear()      # stale data, start a fresh window
            self._history.append(self._last)
        self._history.append((ms, ticks_l, ticks_r))
        while len(self._history) > 2 and \
                (ms - self._history[1][0]) / 1000.0 >= self.velocity_window:
            self._history.popleft()
        old_ms, old_l, old_r = self._history[0]
        win = (ms - old_ms) / 1000.0
        if win > 0:
            wl = (ticks_l - old_l) * self.rad_per_tick / win   # rad/s
            wr = (ticks_r - old_r) * self.rad_per_tick / win
            s.left_speed, s.right_speed = wl, wr
            vl, vr = wl * self.wheel_radius, wr * self.wheel_radius
            s.v = 0.5 * (vl + vr)
            s.w = (vr - vl) / self.wheel_base

        s.left_angle = (ticks_l + self._tick_offset_l) * self.rad_per_tick
        s.right_angle = (ticks_r + self._tick_offset_r) * self.rad_per_tick
        self._last = (ms, ticks_l, ticks_r)
        return s

    def _start(self, ms, ticks_l, ticks_r):
        self._last = (ms, ticks_l, ticks_r)
        self._history.clear()
        self._history.append(self._last)
        s = self.state
        s.v = s.w = s.left_speed = s.right_speed = 0.0
        s.left_angle = (ticks_l + self._tick_offset_l) * self.rad_per_tick
        s.right_angle = (ticks_r + self._tick_offset_r) * self.rad_per_tick

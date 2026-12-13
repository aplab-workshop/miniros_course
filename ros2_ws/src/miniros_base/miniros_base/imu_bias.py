"""Gyro bias estimation while the robot stands still (no ROS dependency).

MPU6050 gyros have an offset of a few 0.01 rad/s (measured on this robot:
about -0.03 / -0.023 rad/s on X / Y). Uncorrected, 0.02 rad/s of yaw rate
offset is ~70 deg of heading drift per minute in the EKF.

At start-up the bridge averages the gyro for `duration` seconds. Samples are
only used while the wheels do not move; any motion restarts the average.
Until the estimate is ready, the bias is zero and `ready` is False.
"""

from typing import Sequence, Tuple


class GyroBias:

    def __init__(self, duration: float = 3.0, max_rate: float = 0.2):
        self.duration = duration
        self.max_rate = max_rate      # rad/s; larger readings = robot is moving
        self.bias: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.ready = duration <= 0
        self._sum = [0.0, 0.0, 0.0]
        self._n = 0
        self._t0 = None

    def restart(self):
        self._sum = [0.0, 0.0, 0.0]
        self._n = 0
        self._t0 = None

    def add(self, t: float, gyro: Sequence[float], still: bool) -> bool:
        """Feed one sample (t in seconds). Returns True when the bias just became ready."""
        if self.ready:
            return False
        if not still or any(abs(g) > self.max_rate for g in gyro):
            self.restart()
            return False
        if self._t0 is None:
            self._t0 = t
        for i in range(3):
            self._sum[i] += gyro[i]
        self._n += 1
        if t - self._t0 >= self.duration and self._n >= 10:
            self.bias = tuple(s / self._n for s in self._sum)
            self.ready = True
            return True
        return False

    def correct(self, gyro: Sequence[float]) -> Tuple[float, float, float]:
        return (gyro[0] - self.bias[0], gyro[1] - self.bias[1], gyro[2] - self.bias[2])

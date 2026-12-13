"""Assemble LDS02RR packets into full 360-degree scans (no ROS dependency).

Each LDS packet holds 4 readings (sensor angles index*4 .. index*4+3 degrees).
A scan is complete when the packet index wraps around (e.g. 89 -> 0).

Angle convention
  The sensor counts its degrees in its own rotation direction. ROS LaserScan
  angles are counter-clockwise (REP 103). With reverse=True the sensor degree
  d is placed at ROS angle -d (i.e. the sensor turns clockwise seen from above).
  offset_deg rotates the whole scan so that 0 deg points to the robot front.
  BOTH ARE NOT VERIFIED on this robot - check with an object in front / left.
"""

import math
from dataclasses import dataclass
from typing import List, Optional

NUM_READINGS = 360


@dataclass
class Scan:
    ranges: List[float]      # m, ROS order: index i = angle_min + i * 1 deg (CCW)
    rpm: float               # mean spin speed during the scan
    packets: int             # packets received (90 = complete)


class ScanAssembler:

    def __init__(self, range_min: float = 0.15, range_max: float = 6.0,
                 reverse: bool = True, offset_deg: float = 0.0,
                 min_packets: int = 45):
        self.range_min = range_min
        self.range_max = range_max
        self.reverse = reverse
        self.offset_deg = offset_deg
        self.min_packets = min_packets
        self._last_index = None
        self._started = False       # first (partial) revolution is dropped
        self._reset()

    def _reset(self):
        self._ranges = [math.inf] * NUM_READINGS
        self._rpm_sum = 0.0
        self._packets = 0

    def _ros_index(self, sensor_deg: int) -> int:
        a = -sensor_deg if self.reverse else sensor_deg
        return int(round(a + self.offset_deg)) % NUM_READINGS

    def feed(self, index: int, rpm: float, dist_mm) -> Optional[Scan]:
        """Add one packet; returns a Scan when a revolution has finished."""
        scan = None
        if self._last_index is not None and index < self._last_index:
            # wrapped -> the previous revolution is finished
            if self._started and self._packets >= self.min_packets:
                scan = Scan(self._ranges, self._rpm_sum / self._packets, self._packets)
            self._started = True
            self._reset()
        self._last_index = index

        for k, mm in enumerate(dist_mm):
            r = mm / 1000.0
            # inf = no valid return (invalid flag, too close or too far)
            if mm > 0 and self.range_min <= r <= self.range_max:
                self._ranges[self._ros_index(index * 4 + k)] = r
        self._rpm_sum += rpm
        self._packets += 1
        return scan

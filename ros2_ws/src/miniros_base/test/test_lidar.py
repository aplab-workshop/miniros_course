import math

from miniros_base.lidar import ScanAssembler


def revolution(asm, dist_mm=1000, rpm=300.0, skip=()):
    """Feed packets 0..89; returns any scan produced."""
    out = []
    for idx in range(90):
        if idx in skip:
            continue
        s = asm.feed(idx, rpm, (dist_mm,) * 4)
        if s is not None:
            out.append(s)
    return out


def test_first_partial_revolution_dropped_then_scans():
    asm = ScanAssembler(reverse=False)
    assert revolution(asm) == []            # first revolution: nothing yet
    assert revolution(asm) == []            # wrap: first one dropped (normally partial)
    scans = revolution(asm)                 # wrap: second revolution published
    assert len(scans) == 1
    s = scans[0]
    assert s.packets == 90 and s.rpm == 300.0
    assert all(r == 1.0 for r in s.ranges)


def test_range_limits_and_invalid():
    asm = ScanAssembler(range_min=0.15, range_max=6.0, reverse=False)
    revolution(asm)
    asm.feed(0, 300.0, (0, 100, 7000, 2000))   # invalid, too close, too far, ok
    for idx in range(1, 90):
        asm.feed(idx, 300.0, (1000,) * 4)
    s = asm.feed(0, 300.0, (1000,) * 4)
    assert s.ranges[0] == math.inf
    assert s.ranges[1] == math.inf
    assert s.ranges[2] == math.inf
    assert s.ranges[3] == 2.0


def test_reverse_and_offset_mapping():
    asm = ScanAssembler(reverse=True, offset_deg=0.0)
    assert asm._ros_index(0) == 0
    assert asm._ros_index(90) == 270      # sensor 90 deg clockwise = ROS -90 deg
    asm = ScanAssembler(reverse=False, offset_deg=180.0)
    assert asm._ros_index(0) == 180
    assert asm._ros_index(270) == 90


def test_incomplete_revolution_rejected():
    asm = ScanAssembler(reverse=False, min_packets=45)
    revolution(asm)
    revolution(asm, skip=range(0, 60))     # only 30 packets
    scans = revolution(asm)
    assert scans == []                     # the 30-packet revolution was dropped

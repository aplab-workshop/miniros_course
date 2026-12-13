import pytest

from miniros_base.imu_bias import GyroBias

BIAS = (-0.03, -0.023, 0.004)


def feed(est, seconds, still=True, start=0.0, rate=100):
    t = start
    for _ in range(int(seconds * rate)):
        est.add(t, BIAS, still)
        t += 1.0 / rate
    return t


def test_bias_ready_after_duration():
    est = GyroBias(duration=3.0)
    feed(est, 2.0)
    assert not est.ready
    feed(est, 1.5, start=2.0)
    assert est.ready
    assert est.bias == pytest.approx(BIAS)
    assert est.correct(BIAS) == pytest.approx((0.0, 0.0, 0.0))


def test_motion_restarts_average():
    est = GyroBias(duration=3.0)
    t = feed(est, 2.5)
    est.add(t, BIAS, still=False)          # wheels moved
    t = feed(est, 2.5, start=t)
    assert not est.ready                   # 2.5 s since the restart is not enough
    feed(est, 1.0, start=t)
    assert est.ready


def test_large_rate_counts_as_motion():
    est = GyroBias(duration=1.0, max_rate=0.2)
    t = feed(est, 0.9)
    est.add(t, (0.0, 0.0, 0.5), still=True)   # picked up and turned by hand
    assert est._n == 0


def test_disabled():
    est = GyroBias(duration=0.0)
    assert est.ready and est.bias == (0.0, 0.0, 0.0)

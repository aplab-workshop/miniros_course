from miniros_base.cmd_vel_mux import Source, TwistMux


def make():
    return TwistMux([Source('nav', 'cmd_vel_nav', 2, 0.5),
                     Source('teleop', 'cmd_vel_teleop', 1, 0.5)])


def test_no_source():
    m = make()
    assert m.active(0.0) is None and m.command(0.0) is None


def test_teleop_overrides_nav():
    m = make()
    m.update('nav', 0.1, 0.0, 0.0)
    assert m.active(0.1) == 'nav'
    m.update('teleop', 0.0, 0.5, 0.2)
    assert m.active(0.3) == 'teleop' and m.command(0.3) == (0.0, 0.5)


def test_timeout_falls_back():
    m = make()
    m.update('teleop', 0.05, 0.0, 0.0)
    m.update('nav', 0.1, 0.0, 0.55)
    assert m.active(0.4) == 'teleop'
    assert m.active(0.6) == 'nav'          # teleop expired
    assert m.active(1.2) is None           # nav expired too

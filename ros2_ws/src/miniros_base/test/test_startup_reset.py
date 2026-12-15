from miniros_base.startup_reset import StartupReset


def make():
    return StartupReset(silent_s=5.0, retry_s=15.0, max_tries=3)


def test_no_reset_before_port_is_open():
    r = make()
    assert not r.should_reset(100.0)


def test_no_reset_while_waiting_for_first_data():
    r = make()
    r.on_open(10.0)
    assert not r.should_reset(14.9)


def test_reset_when_silent_after_open():
    r = make()
    r.on_open(10.0)
    assert r.should_reset(15.0)
    assert r.tries == 1


def test_retry_only_after_retry_interval():
    r = make()
    r.on_open(10.0)
    assert r.should_reset(15.0)
    assert not r.should_reset(29.9)
    assert r.should_reset(30.0)


def test_gives_up_after_max_tries():
    r = make()
    r.on_open(0.0)
    assert [r.should_reset(t) for t in (5.0, 20.0, 35.0, 50.0, 65.0)] == \
        [True, True, True, False, False]


def test_never_resets_once_data_was_received():
    # an ESP32 reset clears a latched E-stop: after the first frame only a person may reset
    r = make()
    r.on_open(0.0)
    r.on_frame()
    assert not r.should_reset(100.0)
    r.on_open(200.0)          # port re-opened later (USB glitch): still never
    assert not r.should_reset(300.0)


def test_frame_after_a_reset_disarms():
    r = make()
    r.on_open(0.0)
    assert r.should_reset(5.0)
    r.on_frame()
    assert not r.should_reset(40.0)


def test_reopen_restarts_the_silent_timer():
    r = make()
    r.on_open(0.0)
    r.on_open(4.0)            # port closed and opened again before any data
    assert not r.should_reset(8.0)
    assert r.should_reset(9.0)

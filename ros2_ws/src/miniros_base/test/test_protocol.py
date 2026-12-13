from miniros_base import protocol


def test_checksum_known_value():
    # XOR of "RST" = 0x52 ^ 0x53 ^ 0x54 = 0x55
    assert protocol.checksum('RST') == 0x55
    assert protocol.encode('RST') == b'$RST*55\n'


def test_round_trip_cmd():
    p = protocol.FrameParser()
    assert p.feed(protocol.encode_cmd(0.1, -0.5)) == ['CMD,0.1000,-0.5000']
    assert (p.good, p.bad) == (1, 0)


def test_round_trip_pid():
    p = protocol.FrameParser()
    assert p.feed(protocol.encode_pid(150, 800)) == ['PID,150.000,800.000']


def test_bad_checksum_rejected():
    p = protocol.FrameParser()
    assert p.feed(b'$RST*00\n') == []
    assert p.bad == 1


def test_garbage_and_split_frames():
    p = protocol.FrameParser()
    frame = protocol.encode('STA,0,0,1')
    out = p.feed(b'noise\x00\xff' + frame[:5])
    out += p.feed(frame[5:])
    assert out == ['STA,0,0,1']


def test_parse_odo_and_status():
    odo = protocol.parse_odo('ODO,1234,10,-5,0.1000,0.2000,50,-60,0.1500,0.1500')
    assert odo is not None
    assert odo.ticks_right == -5 and odo.pwm_right == -60
    assert protocol.parse_odo('ODO,1,2') is None
    sta = protocol.parse_status('STA,1,0,1')
    assert sta.estop_latched and not sta.estop_pressed and sta.cmd_ok
    sta = protocol.parse_status('STA,0,0,1,1,1,13')
    assert sta.imu_ok and sta.lidar_on and sta.lidar_bad == 13 and not sta.extended
    sta = protocol.parse_status('STA,1,1,0,1,1,4,298,171,0,1,0')
    assert sta.extended and sta.estop_pressed and sta.lidar_rpm == 298
    assert sta.lidar_pwm == 171 and not sta.lidar_manual and sta.led_on and not sta.buzzer_on
    assert protocol.parse_status('STA,1,1,0,1,1,4,298') is None


def test_encode_device_test_frames():
    assert protocol.encode_ldp(0) == protocol.encode('LDP,0')
    assert protocol.encode_ldp(999) == protocol.encode('LDP,255')
    assert protocol.encode_buz(2, 1000, 128, 400) == protocol.encode('BUZ,2,1000,128,400')
    assert protocol.encode_buz(7, 1, -5, 99999) == protocol.encode('BUZ,0,50,0,2000')
    assert protocol.encode_led(True, 600) == protocol.encode('LED,1,600')
    assert protocol.encode_led(False, -1) == protocol.encode('LED,0,0')


def test_parse_imu_and_lds():
    imu = protocol.parse_imu('IMU,500,0.120,-0.050,9.810,-0.03000,-0.02300,0.00100')
    assert imu.ms == 500 and imu.accel[2] == 9.81 and imu.gyro[0] == -0.03
    assert protocol.parse_imu('IMU,1,2,3') is None
    lds = protocol.parse_lds('LDS,89,19200,1000,0,250,6000')
    assert lds.index == 89 and lds.rpm == 300.0 and lds.dist_mm == (1000, 0, 250, 6000)
    assert protocol.parse_lds('LDS,90,19200,1,2,3,4') is None     # index out of range
    assert protocol.encode_lid(True) == protocol.encode('LID,1')


def test_many_frames_in_one_chunk():
    p = protocol.FrameParser()
    data = b''.join(protocol.encode(f'LDS,{i},19200,1,2,3,4') for i in range(90))
    assert len(p.feed(data)) == 90 and p.bad == 0
    # CR line endings and a corrupted frame in between
    assert p.feed(b'$CMD,1*00\r' + protocol.encode('RST')) == ['RST']
    assert p.bad == 1

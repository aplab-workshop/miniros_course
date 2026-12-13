"""Mini ROS Lab serial protocol (Raspberry Pi side).

One frame per line, NMEA style::

    $<BODY>*<CS>\\n

``BODY`` is comma separated fields (e.g. ``CMD,0.100,0.500``) and ``CS`` is the
XOR of every byte of BODY written as two uppercase hex digits.

Pi -> ESP32:  ``CMD,<v>,<w>``, ``RST``, ``LID,<0|1>``, ``PID,<kp>,<ki>`` (tuning),
              ``LDP,<pwm>``, ``BUZ,<mode>,<hz>,<duty>,<ms>``, ``LED,<0|1>,<ms>`` (device test, v0.5)
ESP32 -> Pi:  ``ODO,...``, ``IMU,...``, ``LDS,...``, ``STA,...``, ``LOG,...``

Same rules as firmware/esp32/robot_controller/protocol.h. This module has no
ROS dependency so it can be unit tested on any machine.
"""

from dataclasses import dataclass
from typing import List, Optional, Tuple

MAX_FRAME_LEN = 200


def checksum(body: str) -> int:
    cs = 0
    for b in body.encode('ascii'):
        cs ^= b
    return cs


def encode(body: str) -> bytes:
    return f'${body}*{checksum(body):02X}\n'.encode('ascii')


def encode_cmd(v: float, w: float) -> bytes:
    return encode(f'CMD,{v:.4f},{w:.4f}')


def encode_pid(kp: float, ki: float) -> bytes:
    """Wheel PI gains (tuning only, the ESP32 forgets them on reset)."""
    return encode(f'PID,{kp:.3f},{ki:.3f}')


def encode_lid(on: bool) -> bytes:
    """LiDAR motor on/off. The ESP32 stops the motor if LID,1 is not repeated."""
    return encode('LID,1' if on else 'LID,0')


BUZZER_OFF, BUZZER_ACTIVE, BUZZER_PASSIVE = 0, 1, 2
TEST_MAX_MS = 2000          # firmware limit for BUZ / LED hold time


def _clamp(x, lo, hi):
    return max(lo, min(hi, int(x)))


def encode_ldp(pwm: int) -> bytes:
    """LiDAR PWM: 0 = automatic (300 RPM control), 1..255 = manual fixed PWM."""
    return encode(f'LDP,{_clamp(pwm, 0, 255)}')


def encode_buz(mode: int, hz: int, duty: int, ms: int) -> bytes:
    """Buzzer test: mode 0 off, 1 active buzzer (DC), 2 passive (tone hz, duty 0..255).
    The ESP32 turns it off after ms, so keep repeating while it should sound."""
    mode = mode if mode in (BUZZER_OFF, BUZZER_ACTIVE, BUZZER_PASSIVE) else BUZZER_OFF
    return encode(f'BUZ,{mode},{_clamp(hz, 50, 10000)},{_clamp(duty, 0, 255)},'
                  f'{_clamp(ms, 0, TEST_MAX_MS)}')


def encode_led(on: bool, ms: int) -> bytes:
    """Force the status LED on/off for ms; ms 0 returns it to the status pattern."""
    return encode(f'LED,{1 if on else 0},{_clamp(ms, 0, TEST_MAX_MS)}')


class FrameParser:
    """Accumulates raw serial bytes and returns valid frame bodies.

    Works line by line with bytes operations (the ESP32 sends ~600 frames/s,
    a per-byte Python loop would waste CPU on the Pi).
    """

    def __init__(self):
        self._buf = bytearray()
        self.good = 0
        self.bad = 0

    def feed(self, data: bytes) -> List[str]:
        self._buf += data.replace(b'\r', b'\n')
        bodies = []
        while True:
            end = self._buf.find(b'\n')
            if end < 0:
                break
            line = bytes(self._buf[:end])
            del self._buf[:end + 1]
            start = line.rfind(b'$')          # a '$' always starts a new frame
            if start < 0:
                continue                      # noise between frames
            body = self._validate(line[start + 1:])
            if body is None:
                self.bad += 1
            else:
                self.good += 1
                bodies.append(body)
        # no newline for a long time: drop the garbage, keep a possible frame start
        if len(self._buf) > MAX_FRAME_LEN:
            start = self._buf.rfind(b'$')
            if start < 0 or len(self._buf) - start > MAX_FRAME_LEN:
                self._buf.clear()
                self.bad += 1
            else:
                del self._buf[:start]
        return bodies

    @staticmethod
    def _validate(raw: bytes) -> Optional[str]:
        if len(raw) < 4 or len(raw) > MAX_FRAME_LEN or raw[-3:-2] != b'*':
            return None
        try:
            text = raw.decode('ascii')
            cs = int(text[-2:], 16)
        except (UnicodeDecodeError, ValueError):
            return None
        body = text[:-3]
        return body if checksum(body) == cs else None


@dataclass
class Odo:
    ms: int
    ticks_left: int
    ticks_right: int
    vel_left: float      # measured wheel speed m/s
    vel_right: float
    pwm_left: int
    pwm_right: int
    target_left: float   # ramped target wheel speed m/s
    target_right: float


@dataclass
class Status:
    estop_latched: bool
    estop_pressed: bool
    cmd_ok: bool
    imu_ok: bool = False
    lidar_on: bool = False
    lidar_bad: int = 0       # cumulative LiDAR packets with a bad checksum
    extended: bool = False   # firmware >= v0.5 sent the fields below
    lidar_rpm: int = 0
    lidar_pwm: int = 0
    lidar_manual: bool = False
    led_on: bool = False
    buzzer_on: bool = False


@dataclass
class Imu:
    ms: int
    accel: Tuple[float, float, float]   # m/s^2, sensor axes
    gyro: Tuple[float, float, float]    # rad/s, sensor axes


@dataclass
class Lds:
    index: int                # 0..89, sensor angles index*4 .. index*4+3 (degrees)
    rpm: float
    dist_mm: Tuple[int, int, int, int]  # 0 = invalid


def parse_odo(body: str) -> Optional[Odo]:
    f = body.split(',')
    if len(f) != 10 or f[0] != 'ODO':
        return None
    try:
        return Odo(int(f[1]), int(f[2]), int(f[3]), float(f[4]), float(f[5]),
                   int(f[6]), int(f[7]), float(f[8]), float(f[9]))
    except ValueError:
        return None


def parse_status(body: str) -> Optional[Status]:
    """STA,<latched>,<pressed>,<cmd_ok>[,<imu_ok>,<lidar_on>,<lidar_bad>
    [,<lidar_rpm>,<lidar_pwm>,<lidar_manual>,<led>,<buzzer>]]"""
    f = body.split(',')
    if len(f) not in (4, 7, 12) or f[0] != 'STA':
        return None
    try:
        s = Status(f[1] == '1', f[2] == '1', f[3] == '1')
        if len(f) >= 7:
            s.imu_ok, s.lidar_on, s.lidar_bad = f[4] == '1', f[5] == '1', int(f[6])
        if len(f) == 12:
            s.extended = True
            s.lidar_rpm, s.lidar_pwm = int(f[7]), int(f[8])
            s.lidar_manual, s.led_on, s.buzzer_on = f[9] == '1', f[10] == '1', f[11] == '1'
        return s
    except ValueError:
        return None


def parse_imu(body: str) -> Optional[Imu]:
    f = body.split(',')
    if len(f) != 8 or f[0] != 'IMU':
        return None
    try:
        v = [float(x) for x in f[2:]]
        return Imu(int(f[1]), (v[0], v[1], v[2]), (v[3], v[4], v[5]))
    except ValueError:
        return None


def parse_lds(body: str) -> Optional[Lds]:
    f = body.split(',')
    if len(f) != 7 or f[0] != 'LDS':
        return None
    try:
        index = int(f[1])
        if not 0 <= index <= 89:
            return None
        d = tuple(int(x) for x in f[3:7])
        return Lds(index, int(f[2]) / 64.0, d)
    except ValueError:
        return None

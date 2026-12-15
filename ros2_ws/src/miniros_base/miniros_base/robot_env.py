"""Per-robot overrides of config/base.yaml, read from the environment.

config/robot.env (systemd EnvironmentFile, mirrored in ~/.bashrc) holds the values
that differ between robots, so base.yaml stays the same on every robot.

    MINIROS_TICKS_PER_REV=2900   encoder ticks per wheel revolution (X2); set it on a
                                 robot with a different gearbox. Must equal
                                 TICKS_PER_REV of the motor profile in the firmware.
"""

TICKS_MIN, TICKS_MAX = 100, 20000


def bridge_overrides(env):
    """serial_bridge parameters from the environment; {} = keep base.yaml."""
    out = {}
    raw = env.get('MINIROS_TICKS_PER_REV', '').strip()
    if raw:
        if not raw.isdigit() or not TICKS_MIN <= int(raw) <= TICKS_MAX:
            raise ValueError(
                f'MINIROS_TICKS_PER_REV={raw!r}: expected a whole number '
                f'{TICKS_MIN}..{TICKS_MAX} (check config/robot.env)')
        out['ticks_per_rev'] = int(raw)
    return out

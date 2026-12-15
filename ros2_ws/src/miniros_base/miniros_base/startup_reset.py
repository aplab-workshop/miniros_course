"""When to reset a silent ESP32 at start-up (decision only; serial_bridge pulses RTS).

Seen 2026-12-13 on miniROS100 (CP210x USB-UART): after a battery swap the Pi and the
ESP32 powered up together and the ESP32 never started its program; the bridge opened
the port but got no frame at all. A reset through the USB-UART (RTS -> EN) fixed it.

Safety: a reset clears a latched E-stop (the firmware boots unlatched unless the switch
is pressed), and the E-stop may only be reset by a person. So the bridge resets the
ESP32 ONLY while it has never received a valid frame since it started. Once a frame
has arrived, a later silence is reported but never "fixed" by a reset.
"""


class StartupReset:
    def __init__(self, silent_s=5.0, retry_s=15.0, max_tries=3):
        self.silent_s = silent_s
        self.retry_s = retry_s
        self.max_tries = max_tries
        self.tries = 0
        self.armed = True          # False forever after the first valid frame
        self.opened_at = None
        self.last_reset = None

    def on_open(self, now):
        self.opened_at = now

    def on_frame(self):
        self.armed = False

    def should_reset(self, now):
        if not self.armed or self.opened_at is None or self.tries >= self.max_tries:
            return False
        if now - self.opened_at < self.silent_s:
            return False
        if self.last_reset is not None and now - self.last_reset < self.retry_s:
            return False
        self.last_reset = now
        self.tries += 1
        return True

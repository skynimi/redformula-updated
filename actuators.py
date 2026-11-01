"""Two front ESC outputs. No steering-servo channel is opened or written."""
import math
from pwm import PWMChannel, find_chip


def motor_to_us(command, cfg):
    if not math.isfinite(command):
        return cfg.ESC_MIN_US
    command = max(0.0, min(command, 1.0))
    if command < cfg.ESC_START_DEADBAND:
        return cfg.ESC_MIN_US
    return cfg.ESC_MIN_US + command * (cfg.ESC_MAX_US - cfg.ESC_MIN_US)


class FrontDrive:
    def __init__(self, cfg):
        self.cfg = cfg
        self.escs = []
        chip = find_chip(cfg.PWM_CHIP)
        print(f"[PWM] using {chip}")
        try:
            for channel in (cfg.ESC_LEFT_CHANNEL, cfg.ESC_RIGHT_CHANNEL):
                esc = PWMChannel(chip, channel, cfg.PWM_FREQUENCY_HZ)
                self.escs.append(esc)
                esc.set_pulse_us(cfg.ESC_MIN_US)
        except BaseException:
            self.stop()
            raise

    def write(self, left, right):
        try:
            for esc, command in zip(self.escs, (left, right)):
                esc.set_pulse_us(motor_to_us(command, self.cfg))
        except BaseException:
            self.stop()
            raise

    def stop(self):
        """Attempt BOTH outputs even if one write fails. Return any errors."""
        errors = []
        for esc in self.escs:
            try:
                esc.set_pulse_us(self.cfg.ESC_MIN_US)
            except Exception as exc:
                errors.append(exc)
                print(f"[STOP] ESC write failed: {exc}")
        return errors

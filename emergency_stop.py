#!/usr/bin/env python3
"""Command BOTH front ESCs to zero drive; do not touch the old servo channel."""
import config as cfg
from pwm import PWMChannel, find_chip


def main():
    chip = find_chip(cfg.PWM_CHIP)
    errors = []
    for channel in (cfg.ESC_LEFT_CHANNEL, cfg.ESC_RIGHT_CHANNEL):
        try:
            PWMChannel(chip, channel, cfg.PWM_FREQUENCY_HZ).set_pulse_us(cfg.ESC_MIN_US)
        except Exception as exc:
            errors.append(exc)
            print(f"Could not stop channel {channel}: {exc}")
    if errors:
        raise SystemExit(1)
    print("Both front ESCs commanded to zero drive (coast, unless ESC braking is enabled).")


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Bench-test LEFT FRONT then RIGHT FRONT motor at up to 10% command.
ALL wheels lifted; no propellers. sudo python3 test_motor.py
Both must turn the wheels FORWARD. Disconnect battery before swapping any
 two motor phase wires to reverse a motor. Do not swap ESC power polarity.
"""
import time
import config as cfg
from actuators import FrontDrive
from control import validate_config


def main():
    validate_config(cfg)
    input("ALL wheels lifted and clear? Press Enter...")
    drive = FrontDrive(cfg)
    try:
        time.sleep(cfg.ESC_ARM_SECONDS)
        for side in (0, 1):
            print(f"Testing {'LEFT' if side == 0 else 'RIGHT'} FRONT motor")
            for pct in range(11):
                commands = [0.0, 0.0]
                commands[side] = pct / 100.0
                drive.write(*commands)
                time.sleep(0.3)
            time.sleep(2)
            drive.stop()
            time.sleep(1.5)
    except KeyboardInterrupt:
        pass
    finally:
        if drive.stop():
            raise RuntimeError("Could not send minimum to every ESC")
        print("Both front ESCs commanded to zero drive.")


if __name__ == "__main__":
    main()

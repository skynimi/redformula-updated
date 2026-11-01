#!/usr/bin/env python3
"""Calibrate both forward-only ESCs using their documented endpoint procedure.
Lift ALL wheels; remove propellers if fitted. Start with ESC battery disconnected.
Run: sudo python3 calibrate_esc.py
"""
import time
import config as cfg
from actuators import FrontDrive
from control import validate_config


def main():
    validate_config(cfg)
    input("ALL wheels lifted and ESC battery UNPLUGGED? Press Enter...")
    drive = FrontDrive(cfg)
    try:
        drive.write(1.0, 1.0)
        input("Sending FULL throttle calibration signal. Plug in ESC battery.\n"
              "Follow BOTH ESCs' calibration beep instructions, then press Enter for MINIMUM...")
        drive.stop()
        time.sleep(4)
        print("Check both ESCs confirmed calibration, then unplug the battery.")
    except KeyboardInterrupt:
        pass
    finally:
        if drive.stop():
            raise RuntimeError("Could not send minimum to every ESC")


if __name__ == "__main__":
    main()

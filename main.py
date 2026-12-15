#!/usr/bin/env python3
"""Front differential drive with PID heading hold and a motor-free preview."""
import argparse
import signal
from pathlib import Path
import time

import config as cfg
from actuators import FrontDrive
from control import CarController
from imu import MPU6050

LEVEL_COLOURS = [(0, 255, 0), (255, 140, 0), (255, 0, 0)]
TRIM_FILE = Path(__file__).resolve().with_name("alignment.json")


def save_trim(car):
    try:
        car.alignment.save(TRIM_FILE)
    except OSError as exc:
        print(f"[TRIM] Could not save alignment: {exc}")


def _sigterm(*_):
    raise SystemExit(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--no-imu", action="store_true", help="run without gyro assistance")
    parser.add_argument("--dry-run", action="store_true",
                        help="show live commands without opening PWM or saving trim")
    args = parser.parse_args()
    from controller import DualSense

    car = CarController(cfg)  # validate settings before touching hardware
    try:
        car.alignment.load(TRIM_FILE)
    except (ValueError, OSError) as exc:
        print(f"[TRIM] Using zero preset offsets: {exc}")
    signal.signal(signal.SIGTERM, _sigterm)
    print(f"=== RedFormula FRONT differential drive | mass {cfg.CAR_MASS_KG:.2f} kg ===")
    drive = None if args.dry_run else FrontDrive(cfg)
    imu = None
    try:
        if args.dry_run:
            print("[PREVIEW] PWM outputs disabled. Trim changes will not be saved.")
        else:
            print(f"[ESC] arming at zero drive for at least {cfg.ESC_ARM_SECONDS}s...")
        arm_end = time.monotonic() + (0 if args.dry_run else cfg.ESC_ARM_SECONDS)
        if not args.no_imu:
            try:
                imu = MPU6050(cfg.I2C_BUS, cfg.IMU_ADDRESS)
                print("[IMU] calibrating - keep the car still...")
                imu.calibrate(cfg.GYRO_CAL_SECONDS)
                print("[IMU] calibration complete.")
            except Exception as exc:
                print(f"[IMU] unavailable ({exc}); driving without gyro assist.")
                if imu is not None:
                    imu.bus.close()
                imu = None
        while time.monotonic() < arm_end:
            time.sleep(0.05)

        pad = DualSense(cfg)
        print("R2 = drive, L2 = zero drive, left stick = differential steering")
        print("Circle/Square = estimated RPM preset (NOT a measured speed limit)")
        print("D-pad left/right = trim, up = resume learning, down = reset current trim")
        print("Release BOTH triggers to enable drive after startup/reconnection/fault.")
        period = 1.0 / cfg.LOOP_HZ
        last = next_t = time.perf_counter()
        last_print, last_level, imu_errors = 0.0, -1, 0
        next_save = 0.0

        while True:
            now = time.perf_counter()
            dt, last = now - last, now
            steer, throttle, brake, connected, presses = pad.read()
            if connected:
                for action in presses:
                    if isinstance(action, int):
                        car.change_level(action)
                    else:
                        car.adjust_trim(action)
                        print(f"[TRIM] preset {car.level + 1} {action}: "
                              f"{car.alignment.offsets[car.level]:+.1%}")
                if car.level != last_level:
                    last_level = car.level
                    pad.set_lightbar(*LEVEL_COLOURS[car.level % len(LEVEL_COLOURS)])
                    print(f"[PRESET] ~{car.rpm_limit()} motor rpm; throttle cap {car.max_cmd():.1%}")

            yaw, imu_ok = 0.0, False
            if imu is not None:
                try:
                    _, gyro = imu.read()
                    yaw, imu_ok = gyro[cfg.YAW_AXIS] * cfg.YAW_SIGN, True
                    imu_errors = 0
                except OSError:
                    imu_errors += 1
                    if imu_errors == 10:
                        print("[IMU] read errors - check the gyro wiring")

            out = car.update(steer, throttle, brake, connected, yaw, imu_ok, dt, now)

            if drive is not None:
                drive.write(out.motor_left, out.motor_right)
                # Disk writes can block. Only save after sending zero to both ESCs.
                if not out.speed_cmd and car.alignment.dirty and now >= next_save:
                    save_trim(car)
                    next_save = now + 1.0

            if now - last_print > 1.0 / cfg.STATUS_PRINT_HZ:
                last_print = now
                state = "INHIBITED" if out.inhibited else "ZERO-DRIVE" if out.braking else "DRIVE"
                if out.inhibited and (out.motor_left or out.motor_right):
                    state = "INHIBITED (ramping down)"
                mode = "manual" if car.alignment.manual[car.level] else "auto"
                if mode == "auto" and not (imu_ok and cfg.ASSIST_ENABLED and cfg.AUTO_TRIM_ENABLED):
                    mode = "fixed"
                print(f"{'[PREVIEW] ' if args.dry_run else ''}{'PAD' if connected else 'NO-PAD'} {state:10s} "
                      f"base={out.speed_cmd:.2%} L={out.motor_left:.2%} R={out.motor_right:.2%} "
                      f"stick={steer:+.2f} track={out.tracking} Rboost={out.right_boost:.1%} "
                      f"assist={out.assist:+.3f} yaw={yaw:+6.1f} "
                      f"heading={car.heading:+.2f} trim={car.alignment.offsets[car.level]:+.2%} {mode}")

            next_t += period
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.perf_counter()
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        errors = drive.stop() if drive is not None else []
        if imu is not None:
            imu.bus.close()
        if errors:
            raise RuntimeError("Could not send zero drive to every ESC")
        if drive is not None:
            save_trim(car)
            print("Both front ESCs commanded to zero drive. The car may still coast.")


if __name__ == "__main__":
    main()

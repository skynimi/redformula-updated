#!/usr/bin/env python3
"""Front differential drive: sudo python3 main.py [--no-imu]."""
import signal
import sys
import time

import config as cfg
from actuators import FrontDrive
from control import CarController

LEVEL_COLOURS = [(0, 255, 0), (255, 140, 0), (255, 0, 0)]


def _sigterm(*_):
    raise SystemExit(0)


def main():
    from controller import DualSense

    car = CarController(cfg)  # validate settings before touching hardware
    signal.signal(signal.SIGTERM, _sigterm)
    print(f"=== RedFormula FRONT differential drive | mass {cfg.CAR_MASS_KG:.2f} kg ===")
    drive = FrontDrive(cfg)
    imu = None
    try:
        print(f"[ESC] arming at zero drive for at least {cfg.ESC_ARM_SECONDS}s...")
        arm_end = time.monotonic() + cfg.ESC_ARM_SECONDS
        if "--no-imu" not in sys.argv:
            try:
                from imu import MPU6050
                imu = MPU6050(cfg.I2C_BUS, cfg.IMU_ADDRESS)
                print("[IMU] calibrating - keep the car still...")
                imu.calibrate(cfg.GYRO_CAL_SECONDS)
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
        print("Release BOTH triggers to enable drive after startup/reconnection/fault.")
        period = 1.0 / cfg.LOOP_HZ
        last = next_t = time.perf_counter()
        last_print, last_level, imu_errors = 0.0, -1, 0
        while True:
            now = time.perf_counter()
            dt, last = now - last, now
            steer, throttle, brake, connected, presses = pad.read()
            if connected:
                for step in presses:
                    car.change_level(step)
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
            drive.write(out.motor_left, out.motor_right)  # trim already applied inside cap
            if now - last_print > 1.0 / cfg.STATUS_PRINT_HZ:
                last_print = now
                state = "INHIBITED" if out.inhibited else "ZERO-DRIVE" if out.braking else "DRIVE"
                print(f"{'PAD' if connected else 'NO-PAD'} {state:10s} "
                      f"base={out.speed_cmd:5.1%} L={out.motor_left:5.1%} R={out.motor_right:5.1%} "
                      f"steer={out.steer:+.2f} assist={out.assist:+.3f} yaw={yaw:+6.1f}")
            next_t += period
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            else:
                next_t = time.perf_counter()
    except KeyboardInterrupt:
        print("\nStopping...")
    finally:
        errors = drive.stop()
        if imu is not None:
            imu.bus.close()
        if errors:
            raise RuntimeError("Could not send zero drive to every ESC")
        print("Both front ESCs commanded to zero drive. The car may still coast.")


if __name__ == "__main__":
    main()

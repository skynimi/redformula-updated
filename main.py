#!/usr/bin/env python3
"""Front differential drive with peak-range MPU-6050 gyro boost: sudo python3 main.py [--no-imu]."""
import signal
import struct
import sys
import time

import smbus

import config as cfg
from actuators import FrontDrive
from control import CarController

LEVEL_COLOURS = [(0, 255, 0), (255, 140, 0), (255, 0, 0)]

# --- MPU-6050 Registers & Scales ---
PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_XOUT_H = 0x3B

ACCEL_SCALE = 16384.0  # +/- 2g
GYRO_SCALE = 131.0     # +/- 250 deg/s

# --- Aggressive Gyro Boost Tuning ---
EXTRA_YAW_GAIN = 0.020   # Higher = stronger straight-line correction; lower if it wobbles
EXTRA_YAW_SIGN = 1       # Flip to -1 if it turns HARDER into the drift
TARGET_YAW_RATE = 120.0  # Expected deg/s at full steering stick
PEAK_THROTTLE = 1.0      # 1.0 = 100% peak motor output


class MPU6050:
    def __init__(self, bus_num=1, addr=0x68):
        self.bus = smbus.SMBus(bus_num)
        self.addr = addr
        self.gyro_offset = [0.0, 0.0, 0.0]

        self.bus.write_byte_data(self.addr, PWR_MGMT_1, 0x00)
        time.sleep(0.1)
        self.bus.write_byte_data(self.addr, CONFIG, 0x03)       # 44 Hz DLPF (filters motor vibration)
        self.bus.write_byte_data(self.addr, SMPLRT_DIV, 0x04)   # 200 Hz sample rate
        self.bus.write_byte_data(self.addr, GYRO_CONFIG, 0x00)  # +/- 250 deg/s
        self.bus.write_byte_data(self.addr, ACCEL_CONFIG, 0x00) # +/- 2g

    def read_raw(self):
        data = self.bus.read_i2c_block_data(self.addr, ACCEL_XOUT_H, 14)
        ax, ay, az, _temp, gx, gy, gz = struct.unpack(">hhhhhhh", bytes(data))
        return (ax, ay, az), (gx, gy, gz)

    def calibrate(self, seconds=1.5):
        sx = sy = sz = 0.0
        samples = 0
        end_t = time.monotonic() + max(seconds, 0.5)
        while time.monotonic() < end_t:
            _, (gx, gy, gz) = self.read_raw()
            sx += gx
            sy += gy
            sz += gz
            samples += 1
            time.sleep(0.005)
        if samples > 0:
            self.gyro_offset = [sx / samples, sy / samples, sz / samples]

    def read(self):
        (ax, ay, az), (gx, gy, gz) = self.read_raw()
        # X and Y negated to fix axis inversion; Z (yaw) unchanged
        ax = -ax / ACCEL_SCALE
        ay = -ay / ACCEL_SCALE
        az = az / ACCEL_SCALE
        gx = -(gx - self.gyro_offset[0]) / GYRO_SCALE
        gy = -(gy - self.gyro_offset[1]) / GYRO_SCALE
        gz = (gz - self.gyro_offset[2]) / GYRO_SCALE
        return (ax, ay, az), (gx, gy, gz)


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

            left_cmd = out.motor_left
            right_cmd = out.motor_right
            extra_corr = 0.0

            # Full-range gyro boost while actively driving
            if imu_ok and not out.inhibited and not out.braking and out.speed_cmd > 0.05:
                target_yaw = out.steer * TARGET_YAW_RATE
                yaw_error = yaw - target_yaw
                extra_corr = yaw_error * EXTRA_YAW_GAIN * EXTRA_YAW_SIGN

                left_cmd = max(0.0, min(PEAK_THROTTLE, left_cmd - extra_corr))
                right_cmd = max(0.0, min(PEAK_THROTTLE, right_cmd + extra_corr))

            drive.write(left_cmd, right_cmd)

            if now - last_print > 1.0 / cfg.STATUS_PRINT_HZ:
                last_print = now
                state = "INHIBITED" if out.inhibited else "ZERO-DRIVE" if out.braking else "DRIVE"
                print(f"{'PAD' if connected else 'NO-PAD'} {state:10s} "
                      f"base={out.speed_cmd:5.1%} L={left_cmd:5.1%} R={right_cmd:5.1%} "
                      f"steer={out.steer:+.2f} boost={extra_corr:+.3f} yaw={yaw:+6.1f}")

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
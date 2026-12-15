"""Shared MPU6050 driver for heading control and the bench test."""
import struct
import time

# --- MPU-6050 Registers & Scales ---
PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_XOUT_H = 0x3B

ACCEL_SCALE = 16384.0  # +/- 2g
GYRO_SCALE = 131.0     # +/- 250 deg/s


class MPU6050:
    def __init__(self, bus_num=1, addr=0x68):
        import smbus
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
        sums = [0.0] * 3
        squares = [0.0] * 3
        samples = 0
        end_t = time.monotonic() + max(seconds, 0.5)
        while time.monotonic() < end_t:
            _, rates = self.read_raw()
            for i, value in enumerate(rates):
                sums[i] += value
                squares[i] += value * value
            samples += 1
            time.sleep(0.005)
        if not samples:
            raise ValueError("No gyro samples during calibration")
        offsets = [s / samples for s in sums]
        if any(s / samples - b * b > GYRO_SCALE ** 2 for s, b in zip(squares, offsets)):
            raise ValueError("Unstable gyro calibration. Keep the car still and restart.")
        self.gyro_offset = offsets
        return [b / GYRO_SCALE for b in offsets]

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

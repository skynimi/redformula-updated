"""Hardware-free front differential throttle control.

Steer -1 = left, +1 = right. Positive gyro yaw = left (CCW).
Commands are 0..1 forward-only ESC fractions, not measured velocities.
Fixed rear wheels must slip laterally to turn; no exact radius is promised.
"""
from dataclasses import dataclass
import math


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def deadzone(x, dz):
    if abs(x) <= dz:
        return 0.0
    return math.copysign((abs(x) - dz) / (1.0 - dz), x)


def expo(x, e):
    return (1.0 - e) * x + e * x * x * x


def mix_differential(base, steer, gain, cap, left_trim=1.0, right_trim=1.0):
    """Ratio-preserving saturation, including trim; never command reverse.

    The ratio is preserved before the ESC's low-command deadband/nonlinearity.
    This is a throttle mixer, not a closed-loop wheel-speed controller.
    """
    split = gain * clamp(steer, -1.0, 1.0)
    left = max(0.0, base) * (1.0 + split) * left_trim
    right = max(0.0, base) * (1.0 - split) * right_trim
    peak = max(left, right)
    if peak > cap:
        scale = cap / peak
        left, right = left * scale, right * scale
    return clamp(left, 0.0, cap), clamp(right, 0.0, cap)


def validate_config(c):
    def bounded(name, lo, hi, strict_lo=False):
        value = getattr(c, name)
        if not math.isfinite(value) or not lo <= value <= hi or (strict_lo and value == lo):
            raise ValueError(f"Invalid {name}: {value}")

    for name in ("CAR_MASS_KG", "MOTOR_KV", "BATTERY_CELLS", "CELL_MAX_VOLTAGE",
                 "RPM_CALIBRATION", "LEFT_MOTOR_TRIM", "RIGHT_MOTOR_TRIM",
                 "ACCEL_RATE", "COAST_RATE", "LOOP_HZ", "MAX_LOOP_DT_S",
                 "STATUS_PRINT_HZ", "PWM_FREQUENCY_HZ"):
        bounded(name, 0.0, math.inf, strict_lo=True)
    for name in ("STICK_DEADZONE", "TRIGGER_DEADZONE", "ESC_START_DEADBAND"):
        bounded(name, 0.0, 1.0)
        if getattr(c, name) == 1.0:
            raise ValueError(f"{name} must be below 1")
    for name in ("STEER_EXPO", "ASSIST_MAX", "ASSIST_MIN_SPEED"):
        bounded(name, 0.0, 1.0)
    bounded("DIFFERENTIAL_GAIN", 0.0, 1.0, strict_lo=True)
    for name in ("ASSIST_KP", "ASSIST_KD", "ESC_ARM_SECONDS"):
        bounded(name, 0.0, math.inf)
    if not c.RPM_LEVELS or any(not math.isfinite(x) or x <= 0 for x in c.RPM_LEVELS):
        raise ValueError("RPM_LEVELS must contain positive finite estimates")
    if not isinstance(c.START_LEVEL, int) or not 0 <= c.START_LEVEL < len(c.RPM_LEVELS):
        raise ValueError("START_LEVEL is not a preset index")
    channels = (c.ESC_LEFT_CHANNEL, c.ESC_RIGHT_CHANNEL)
    if any(type(x) is not int or x not in range(4) for x in channels) or channels[0] == channels[1]:
        raise ValueError("Two distinct Pi 5 PWM channels (0..3) are required")
    if not (0 < c.ESC_MIN_US < c.ESC_MAX_US < 1_000_000 / c.PWM_FREQUENCY_HZ):
        raise ValueError("ESC pulse endpoints must fit inside the PWM period")
    if c.YAW_SIGN not in (-1, 1) or c.YAW_AXIS not in (0, 1, 2):
        raise ValueError("Invalid gyro axis/sign")


@dataclass
class Outputs:
    steer: float = 0.0
    motor_left: float = 0.0
    motor_right: float = 0.0
    assist: float = 0.0
    braking: bool = False       # zero-drive request; not verified physical braking
    inhibited: bool = False
    speed_cmd: float = 0.0      # legacy name: base THROTTLE command, not speed


class CarController:
    def __init__(self, cfg):
        validate_config(cfg)
        self.c = cfg
        self.level = cfg.START_LEVEL
        self.cmd = 0.0
        self.heading = 0.0
        self.needs_neutral = True
        self.full_rpm = cfg.MOTOR_KV * cfg.BATTERY_CELLS * cfg.CELL_MAX_VOLTAGE

    def rpm_limit(self):
        """Legacy method name: returns a nominal preset, NOT measured rpm."""
        return self.c.RPM_LEVELS[self.level]

    def max_cmd(self):
        return clamp(self.rpm_limit() * self.c.RPM_CALIBRATION / self.full_rpm, 0.0, 1.0)

    def change_level(self, step):
        self.level = clamp(self.level + step, 0, len(self.c.RPM_LEVELS) - 1)

    def _stop(self, *, inhibited=False, braking=False):
        self.cmd = self.heading = 0.0
        return Outputs(inhibited=inhibited, braking=braking)

    def update(self, steer_raw, throttle_raw, brake_raw, connected,
               yaw_rate, imu_ok, dt, now):
        c = self.c
        # Use the real elapsed interval: hiding an overrun with min(dt, ...) is unsafe.
        valid = all(math.isfinite(x) for x in (steer_raw, throttle_raw, brake_raw, dt, now))
        if not connected or not valid or not 0 < dt <= c.MAX_LOOP_DT_S:
            self.needs_neutral = True
            return self._stop(inhibited=True)

        steer_in = expo(deadzone(clamp(steer_raw, -1.0, 1.0), c.STICK_DEADZONE), c.STEER_EXPO)
        throttle = deadzone(clamp(throttle_raw, 0.0, 1.0), c.TRIGGER_DEADZONE)
        brake = deadzone(clamp(brake_raw, 0.0, 1.0), c.TRIGGER_DEADZONE)
        if self.needs_neutral:
            if throttle == 0.0 and brake == 0.0:
                self.needs_neutral = False
            return self._stop(inhibited=self.needs_neutral)
        if brake > 0.0:
            # Never pulse propulsion while the driver is asking to stop.
            return self._stop(braking=True)

        cap = self.max_cmd()
        target = throttle * cap
        if target > self.cmd:
            self.cmd = min(target, self.cmd + c.ACCEL_RATE * dt)
        else:
            self.cmd = max(target, self.cmd - c.COAST_RATE * dt)
        self.cmd = min(self.cmd, cap)  # a lower preset takes effect immediately
        out = Outputs(speed_cmd=self.cmd)

        if (c.ASSIST_ENABLED and imu_ok and math.isfinite(yaw_rate)
                and steer_in == 0.0 and self.cmd > c.ASSIST_MIN_SPEED):
            # Bound heading to avoid accumulating correction indefinitely at saturation.
            limit = c.ASSIST_MAX / c.ASSIST_KP if c.ASSIST_KP > 0.0 else 0.0
            self.heading = clamp(self.heading + yaw_rate * dt, -limit, limit)
            out.assist = clamp(c.ASSIST_KP * self.heading + c.ASSIST_KD * yaw_rate,
                               -c.ASSIST_MAX, c.ASSIST_MAX)
        else:
            self.heading = 0.0
        out.steer = clamp(steer_in + out.assist, -1.0, 1.0)
        out.motor_left, out.motor_right = mix_differential(
            self.cmd, out.steer, c.DIFFERENTIAL_GAIN, cap,
            c.LEFT_MOTOR_TRIM, c.RIGHT_MOTOR_TRIM)
        return out

"""Hardware-free front differential throttle control.

Steer -1 = left, +1 = right. Positive gyro yaw = left (CCW).
Commands are 0..1 forward-only ESC fractions, not measured velocities.
Fixed rear wheels must slip laterally to turn; no exact radius is promised.
"""
from dataclasses import dataclass
import math

from alignment import Alignment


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
    bounded("INHIBIT_RAMP_S", 0.0, 1.0)
    bounded("DIFFERENTIAL_GAIN", 0.0, 1.0, strict_lo=True)
    for name in ("ASSIST_KP", "ASSIST_KI", "ASSIST_KD", "ESC_ARM_SECONDS"):
        bounded(name, 0.0, math.inf)
    bounded("YAW_FILTER_TAU_S", 0.0, 1.0)
    bounded("LOW_SPEED_PID_GAIN", 1.0, 3.0)
    bounded("RIGHT_BOOST_STEP", 0.0, 0.10, strict_lo=True)
    bounded("RIGHT_BOOST_MAX", 0.0, 0.10)
    bounded("RIGHT_BOOST_INTERVAL", 0.01, 5.0)
    bounded("RIGHT_DRIFT_DPS", 0.0, 10.0, strict_lo=True)
    bounded("TRIM_MIN_CMD", 0.0, 1.0)
    bounded("TRIM_LIMIT", 0.0, 0.25, strict_lo=True)
    bounded("TRIM_STEP", 0.0, c.TRIM_LIMIT, strict_lo=True)
    bounded("TRIM_LEARN_DELAY_S", 0.0, math.inf)
    bounded("TRIM_LEARN_RATE", 0.0, 0.05)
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
    right_boost: float = 0.0
    tracking: str = "stopped"


class CarController:
    def __init__(self, cfg):
        validate_config(cfg)
        self.c = cfg
        self.level = cfg.START_LEVEL
        self.cmd = 0.0
        self.alignment = Alignment(cfg)
        self._reset_heading()
        self.needs_neutral = True
        self._last_motors = (0.0, 0.0)
        self._ramp_remaining = 0.0
        self.full_rpm = cfg.MOTOR_KV * cfg.BATTERY_CELLS * cfg.CELL_MAX_VOLTAGE

    def rpm_limit(self):
        """Legacy method name: returns a nominal preset, NOT measured rpm."""
        return self.c.RPM_LEVELS[self.level]

    def max_cmd(self):
        return clamp(self.rpm_limit() * self.c.RPM_CALIBRATION / self.full_rpm, 0.0, 1.0)

    def change_level(self, step):
        level = clamp(self.level + step, 0, len(self.c.RPM_LEVELS) - 1)
        if level != self.level:
            self.level = level
            self._reset_heading()

    def adjust_trim(self, action):
        self.alignment.press(self.level, action)
        self._reset_heading()

    def _reset_heading(self):
        self.heading = self.filtered_yaw = self._integral = 0.0
        self._steady_time = 0.0
        self._steady_target = None
        self._right_boost = 0.0
        self._drift_time = 0.0
        self._boost_backed_off = False

    def _heading_pid(self, yaw, dt):
        # Positive yaw is a left turn. Positive steering corrects to the right.
        c = self.c
        alpha = dt / (c.YAW_FILTER_TAU_S + dt)
        self.filtered_yaw += alpha * (yaw - self.filtered_yaw)
        self.heading = clamp(self.heading + self.filtered_yaw * dt, -30.0, 30.0)
        # A given steering fraction makes a smaller pulse difference at low drive.
        # Schedule on actual base command, so changing presets cannot jump the gain.
        gain = 1.0 + (c.LOW_SPEED_PID_GAIN - 1.0) * max(0.0, 1.0 - 2.0 * self.cmd)
        pd = gain * (c.ASSIST_KP * self.heading + c.ASSIST_KD * self.filtered_yaw)
        # Limit stored bias and only integrate toward saturation if there is room.
        bound = c.ASSIST_MAX / 3
        candidate = clamp(self._integral + gain * c.ASSIST_KI * self.heading * dt, -bound, bound)
        if abs(pd + candidate) <= c.ASSIST_MAX or (pd + candidate) * self.heading < 0:
            self._integral = candidate
        return clamp(pd + self._integral, -c.ASSIST_MAX, c.ASSIST_MAX)

    def _step_right_boost(self, target, yaw, assist, dt):
        """One timed step per sustained drift, held for this straight only."""
        c = self.c
        if (not target or not c.RIGHT_BOOST_MAX or self.alignment.manual[self.level]
                or not c.AUTO_TRIM_ENABLED):
            self._right_boost = self._drift_time = 0.0
            self._boost_backed_off = False
            return
        # Require current and filtered motion in the same direction. A residual
        # heading error alone must never keep adding steps after yaw stops.
        threshold = c.RIGHT_DRIFT_DPS
        if abs(self.cmd - target) > .005 or abs(yaw) > 30.0:
            self._drift_time = 0.0
            return
        # After an overshoot, let PID handle small errors on this straight.
        # Its left/right split is 2 * gain * assist. Require at least half
        # a step of demand before changing the coarse correction again.
        if (self._boost_backed_off
                and 2 * c.DIFFERENTIAL_GAIN * abs(assist) < c.RIGHT_BOOST_STEP / 2):
            self._drift_time = 0.0
            return
        if yaw < 0 and self.filtered_yaw <= -threshold and assist < 0:
            direction = 1
        elif yaw > 0 and self.filtered_yaw >= threshold and assist > 0:
            direction = -1
        else:
            self._drift_time = 0.0
            return
        if direction * self._drift_time < 0:
            self._drift_time = 0.0
        self._drift_time += direction * dt
        # A late gyro sample can justify only one step.
        if abs(self._drift_time) + 1e-12 >= c.RIGHT_BOOST_INTERVAL:
            if direction < 0 and self._right_boost > 0:
                self._boost_backed_off = True
            self._right_boost = clamp(self._right_boost + direction * c.RIGHT_BOOST_STEP,
                                      0.0, c.RIGHT_BOOST_MAX)
            self._drift_time = 0.0

    def _learn_trim(self, target, yaw, assist, dt):
        """Transfer persistent steering effort to the active preset during steady driving."""
        c = self.c
        if (not c.AUTO_TRIM_ENABLED or self.alignment.manual[self.level]
                or self._right_boost or self._drift_time > 0
                or self.cmd < c.TRIM_MIN_CMD or abs(self.cmd - target) > 0.005
                or abs(yaw) > 10.0 or abs(assist) >= c.ASSIST_MAX):
            self._steady_target = None
            self._steady_time = 0.0
            return
        if self._steady_target is None or abs(target - self._steady_target) > 0.01:
            self._steady_target = target
            self._steady_time = 0.0
        self._steady_time += dt
        if self._steady_time < c.TRIM_LEARN_DELAY_S:
            return
        # Ignore derivative spikes. Transfer only the bias accumulated by the PID.
        if abs(self._integral) < 0.0005 or self._integral * assist <= 0:
            return
        ratio = 2 * c.DIFFERENTIAL_GAIN
        step = c.TRIM_LEARN_RATE * dt
        change = self.alignment.adjust(self.level, clamp(self._integral * ratio, -step, step))
        self._integral -= change / ratio

    def _stop(self, *, inhibited=False, braking=False):
        self.cmd = 0.0
        self._reset_heading()
        self._last_motors = (0.0, 0.0)
        self._ramp_remaining = 0.0
        return Outputs(inhibited=inhibited, braking=braking)

    def _ramp_down(self, dt):
        """Scale the last mixed outputs together so neither wheel can speed up."""
        remaining = self._ramp_remaining - dt
        if remaining <= 1e-9 or not any(self._last_motors):
            return self._stop(inhibited=True)
        left, right = self._last_motors
        cap = self.max_cmd()
        scale = min(remaining / self._ramp_remaining, cap / max(left, right))
        self._ramp_remaining = remaining
        self._reset_heading()
        self.cmd = min(self.cmd * scale, cap)
        self._last_motors = (min(left * scale, cap), min(right * scale, cap))
        return Outputs(inhibited=True, speed_cmd=self.cmd, tracking="ramp",
                       motor_left=self._last_motors[0], motor_right=self._last_motors[1])

    def update(self, steer_raw, throttle_raw, brake_raw, connected,
               yaw_rate, imu_ok, dt, now):
        c = self.c
        valid = all(math.isfinite(x) for x in (steer_raw, throttle_raw, brake_raw, dt, now))
        if not connected or not valid or dt <= 0:
            self.needs_neutral = True
            return self._stop(inhibited=True)

        if dt > c.MAX_LOOP_DT_S:
            # A second missed deadline must never extend the slowdown.
            self.needs_neutral = True
            if (dt >= 2 * c.MAX_LOOP_DT_S or self._ramp_remaining > 0
                    or c.INHIBIT_RAMP_S == 0):
                return self._stop(inhibited=True)
            self._ramp_remaining = c.INHIBIT_RAMP_S

        throttle = deadzone(clamp(throttle_raw, 0.0, 1.0), c.TRIGGER_DEADZONE)
        brake = deadzone(clamp(brake_raw, 0.0, 1.0), c.TRIGGER_DEADZONE)
        if brake > 0.0:
            return self._stop(inhibited=self.needs_neutral, braking=True)
        if self._ramp_remaining > 0:
            return self._ramp_down(dt)
        if self.needs_neutral:
            if throttle == 0.0:
                self.needs_neutral = False
            return self._stop(inhibited=self.needs_neutral)

        steer_in = expo(deadzone(clamp(steer_raw, -1.0, 1.0), c.STICK_DEADZONE), c.STEER_EXPO)
        cap = self.max_cmd()
        target = throttle * cap
        if target > self.cmd:
            self.cmd = min(target, self.cmd + c.ACCEL_RATE * dt)
        else:
            self.cmd = max(target, self.cmd - c.COAST_RATE * dt)
        self.cmd = min(self.cmd, cap)  # a lower preset takes effect immediately
        out = Outputs(speed_cmd=self.cmd)

        if steer_in:
            out.tracking = "steering"
        elif not c.ASSIST_ENABLED:
            out.tracking = "disabled"
        elif not imu_ok or not math.isfinite(yaw_rate):
            out.tracking = "no-imu"
        elif self.cmd <= max(c.ASSIST_MIN_SPEED, c.ESC_START_DEADBAND):
            out.tracking = "low" if self.cmd else "stopped"
        else:
            out.tracking = "hold"
            out.assist = self._heading_pid(yaw_rate, dt)
            self._step_right_boost(target, yaw_rate, out.assist, dt)
            out.right_boost = self._right_boost
            self._learn_trim(target, yaw_rate, out.assist, dt)
        if out.tracking != "hold":
            self._reset_heading()
        out.steer = clamp(steer_in + out.assist, -1.0, 1.0)
        trim = self.alignment.offsets[self.level]
        # Apply the step before limiting. At the cap the mixer reduces the left side.
        out.motor_left, out.motor_right = mix_differential(
            self.cmd, out.steer, c.DIFFERENTIAL_GAIN, cap,
            c.LEFT_MOTOR_TRIM * (1.0 + min(trim, 0.0)),
            c.RIGHT_MOTOR_TRIM * (1.0 - max(trim, 0.0)) * (1.0 + out.right_boost))
        self._last_motors = (out.motor_left, out.motor_right)
        return out

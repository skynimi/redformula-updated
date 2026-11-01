"""Auditable SI calculations, separate from open-loop ESC commands.

Ideal differential kinematics are a reference ONLY for fixed-rear-wheel skid
steering. Straight-line load estimates exclude tyre scrub, aero drag, rotating
inertia and load transfer. Never infer actual RPM/torque from PWM duty alone.
"""
import math

GRAVITY_M_S2 = 9.80665


def _finite(**values):
    for name, value in values.items():
        if not math.isfinite(value):
            raise ValueError(f"{name} must be finite")


def _positive(**values):
    _finite(**values)
    for name, value in values.items():
        if value <= 0:
            raise ValueError(f"{name} must be positive")


def ideal_wheel_speeds(speed_m_s, yaw_rad_s, track_m):
    """At front-axle midpoint: positive yaw = LEFT; signed wheel velocities."""
    _finite(speed_m_s=speed_m_s, yaw_rad_s=yaw_rad_s)
    _positive(track_m=track_m)
    half_difference = yaw_rad_s * track_m / 2.0
    return speed_m_s - half_difference, speed_m_s + half_difference


def ideal_chassis_motion(left_m_s, right_m_s, track_m):
    """Return (front-axle midpoint speed m/s, yaw rad/s, signed radius m).

    Positive radius = left turn; straight or stationary => infinite radius.
    This no-slip model is NOT an exact model of the four fixed wheels.
    """
    _finite(left_m_s=left_m_s, right_m_s=right_m_s)
    _positive(track_m=track_m)
    speed = (left_m_s + right_m_s) / 2.0
    yaw = (right_m_s - left_m_s) / track_m
    return speed, yaw, speed / yaw if yaw else math.inf


def wheel_speed_from_motor_rpm(motor_rpm, wheel_radius_m, gear_ratio):
    """gear_ratio = motor rev / wheel rev; no-slip wheel rim speed in m/s."""
    _finite(motor_rpm=motor_rpm)
    _positive(wheel_radius_m=wheel_radius_m, gear_ratio=gear_ratio)
    return motor_rpm * (2.0 * math.pi / 60.0) * wheel_radius_m / gear_ratio


def straight_line_load(mass_kg, acceleration_m_s2, wheel_radius_m, gear_ratio,
                       efficiency, rolling_coefficient=0.0, slope_deg=0.0):
    """Forward, level/uphill acceleration with equal force sharing by 2 motors.

    Returns (total traction N, wheel torque EACH N.m, motor torque EACH N.m).
    rolling_coefficient=0 means IDEAL calculation, not zero measured resistance.
    """
    _positive(mass_kg=mass_kg, wheel_radius_m=wheel_radius_m, gear_ratio=gear_ratio)
    _finite(acceleration_m_s2=acceleration_m_s2, efficiency=efficiency,
            rolling_coefficient=rolling_coefficient, slope_deg=slope_deg)
    if not (acceleration_m_s2 >= 0 and rolling_coefficient >= 0
            and 0 < efficiency <= 1 and 0 <= slope_deg < 90):
        raise ValueError("Require a>=0, Crr>=0, 0<efficiency<=1 and 0<=slope<90 degrees")
    slope = math.radians(slope_deg)
    force = mass_kg * (acceleration_m_s2 + GRAVITY_M_S2 * (
        rolling_coefficient * math.cos(slope) + math.sin(slope)))
    wheel_torque = force * wheel_radius_m / 2.0
    return force, wheel_torque, wheel_torque / (gear_ratio * efficiency)


def drive_yaw_moment(left_force_n, right_force_n, track_m):
    """Applied front-wheel yaw moment, positive LEFT; excludes tyre resistance."""
    _finite(left_force_n=left_force_n, right_force_n=right_force_n)
    _positive(track_m=track_m)
    return (right_force_n - left_force_n) * track_m / 2.0


if __name__ == "__main__":
    import config as cfg
    print(f"Mass: {cfg.CAR_MASS_KG:.3f} kg")
    print(f"Weight: {cfg.CAR_MASS_KG * GRAVITY_M_S2:.5f} N")
    print(f"Ideal straight-line force at 1 m/s^2: {cfg.CAR_MASS_KG:.3f} N (before losses)")
    if all(getattr(cfg, name) is not None for name in
           ("FRONT_TRACK_M", "WHEEL_RADIUS_M", "GEAR_RATIO")):
        _positive(track_m=cfg.FRONT_TRACK_M)
        for rpm in cfg.RPM_LEVELS:
            speed = wheel_speed_from_motor_rpm(rpm, cfg.WHEEL_RADIUS_M, cfg.GEAR_RATIO)
            print(f"IF measured motor speed = {rpm} rpm: ideal wheel rim speed = {speed:.3f} m/s")
    else:
        print("Geometry not measured: no numeric vehicle speed or turn radius reported.")
    print("Fixed rear wheels require tyre scrub; actual turning must be measured.")

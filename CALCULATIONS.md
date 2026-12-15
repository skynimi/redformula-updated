# Front-drive calculations and assumptions

## Known versus unmeasured

Known: total mass **approximately 1.1 kg**, two front motors, two independent
forward-only ESCs, fixed passive rear wheels. The software retains the original
1000 KV motor / 3S LiPo configuration; confirm it matches the installed hardware.

Still needed: front track width, wheel radius, wheelbase, reduction ratio,
front/rear axle weights, centre-of-mass height, tyre/surface behaviour and actual
motor RPM/current/torque under load. No values are silently invented for these.
The `None` geometry fields in `config.py` are intentional.

## 1. Differential command mixer

Let `u` be the base forward throttle fraction, `s` the stick request (-1 left,
+1 right), `g = 0.60` the initial differential gain, and `tL`, `tR` motor trims:

```text
rawL = u × (1 + g × s) × tL
rawR = u × (1 − g × s) × tR
scale = min(1, cap / max(rawL, rawR))   [when either raw command is nonzero]
L = scale × rawL
R = scale × rawR
```

This keeps the requested ratio when the outer motor reaches the cap, unlike
clipping each motor independently. It also prevents trim exceeding the cap.
The gain is dimensionless: multiplying it by vehicle mass would be unjustified.

Example at `u = cap`, unit trims and full right stick:

- Raw commands are `1.6 × cap` and `0.4 × cap`.
- Common scale is `1 / 1.6`.
- Final commands are `L = cap`, `R = 0.25 × cap`.
- Full left swaps the commands. No command is negative.

These are **ESC throttle fractions**, not wheel speeds or guaranteed torque.
ESC minimum-command deadband and motor startup thresholds break the ideal ratio
near zero. Equal throttle also need not produce equal RPM on the ground.

### Heading hold and alignment

With the stick centred, the MPU6050 reports positive yaw for a left turn.
The controller filters yaw rate using `alpha = dt / (tau + dt)` and integrates
the filtered rate to estimate heading error relative to the start of the
straight. Positive error requests positive steering, favouring the left motor
to turn right. The PID combines heading error, its integral and filtered yaw
rate. The integral contribution is limited to one third of `ASSIST_MAX`.

The signed preset offset `b` scales the configured trims before the mixer.
Positive values reduce the right command, negative values reduce the left.

```text
tL = LEFT_MOTOR_TRIM  × (1 + min(b, 0))
tR = RIGHT_MOTOR_TRIM × (1 - max(b, 0)) × (1 + right_boost)
```

During automatic heading hold, the driver adds 0.05 to `right_boost` for
each 0.01 s of qualifying right yaw and subtracts 0.05 for qualifying left yaw.
There is at most one step per gyro sample, even if a loop runs late.
After the first downward step on a straight, further steps require
`2 × DIFFERENTIAL_GAIN × |assist| ≥ RIGHT_BOOST_STEP / 2`. This lets the
PID handle small errors without repeatedly switching between 0 and 0.10.
The value stays between 0 and 0.10. The current and filtered rates must agree
on direction, filtered magnitude must reach 0.5°/s, and PID steering must
oppose the drift. A throttle ramp or raw rate above 30°/s interrupts the
timer. When yaw settles, the current step stays in effect until the end
of the straight. Persistent trim learning pauses while a right step is
pending or active. The normal mixer applies its common scale after this
adjustment. All three PID gains use a multiplier of
`1 + (LOW_SPEED_PID_GAIN - 1) × max(0, 1 - 2 × u)`, where `u` is base throttle.
The steering limit stays the same at every speed.

For small steering corrections, the mixer changes the relative left/right
command difference by about `2 × g × s`. During steady straight driving, the
controller uses that approximation to transfer a limited amount of persistent
integral correction into the preset offset. It subtracts the transferred
amount from the integral term. The local trim file records the offsets and
manual locks. It contains no wheel speed measurements.

## 2. Throttle presets

For the retained configuration, fully charged nominal no-load motor speed is:

```text
1000 rpm/V × 3 cells × 4.2 V/cell = 12,600 rpm
cap = clamp(preset × RPM_CALIBRATION / 12,600, 0, 1)
```

| Preset label (estimated motor rpm) | Throttle cap with calibration = 1 |
|---:|---:|
| 3000 | 0.238095 = 23.81% |
| 6000 | 0.476190 = 47.62% |
| 12600 | 1.000000 = 100% |

The red preset uses the full no-load estimate from the configured motor KV,
cell count and maximum cell voltage. With the default calibration, full R2
can therefore request the configured maximum ESC pulse on both channels.

The old 11.1 V denominator ignored that a standard 3S LiPo reaches 12.6 V when
fully charged. Using 12.6 V avoids that particular underestimate, but does **not**
make these true speed limits: PWM input, ESC control strategy, battery sag,
back-EMF, gearing and load determine the actual speed. KV is a no-load constant,
not an ESC calibration curve. Use wheel/motor feedback for a real RPM controller.

For **measured** motor speed `n` in rpm, motor-to-wheel reduction `G`, and loaded
wheel radius `r` in metres:

```text
wheel rpm = n / G
wheel rim speed = (2πr / 60) × (n / G)    [m/s]
```

This rim speed is vehicle longitudinal speed only when longitudinal slip is
negligible. The code does not convert PWM commands into measured vehicle speed.

## 3. Ideal turning geometry — reference, not a promise for this chassis

For track width `b` in metres and actual left/right wheel velocities `vL`, `vR`,
the ideal no-slip differential model at the driven-axle midpoint is:

```text
v = (vL + vR) / 2                       [m/s]
ω = (vR − vL) / b                       [rad/s, positive LEFT]
vL = v − ωb/2
vR = v + ωb/2
R = v / ω = b(vL + vR) / [2(vR − vL)]   [m, signed; infinite when straight]
```

For a hypothetical actual speed ratio `vL:vR = 4:1`, `R = −5b/6`: right turn.
This ratio is an example, not evidence that a 4:1 PWM ratio creates it. An inner
wheel that is actually stationary gives `|R| = b/2`; setting its ESC to zero does
not ensure that it is stationary, especially with a coasting ESC. A true spin
at the axle midpoint requires opposite wheel velocities, which this forward-only
interface cannot command.

### Why fixed rear wheels invalidate a no-slip prediction

Let the rear axle be a distance `l` behind the front axle. If the front-axle
midpoint has zero lateral velocity, a rigid chassis rotating at `ω` gives the
rear axle lateral velocity `−ωl`. Requiring both fixed axles to have zero lateral
velocity gives `ωl = 0`. With nonzero wheelbase, a no-slip turn is impossible.
Therefore at least some tyres must scrub sideways. Actual turning depends on
the slip at both axles, contact forces, load distribution and the surface.

The simple equations are useful references for checking signs and units, but
cannot establish the actual radius or gyro response of this car. A caster/omni
rear support would change the mechanical constraint; it is not assumed here.

## 4. Where the 1.1 kg mass enters

Using standard gravity `g₀ = 9.80665 m/s²`:

```text
Weight W = mg₀ = 1.1 × 9.80665 = 10.787315 N ≈ 10.79 N
```

For straight-line forward acceleration `a`, rolling-resistance coefficient
`Crr`, and an uphill slope `θ`:

```text
Total traction F = ma + Crr × mg₀ cos(θ) + mg₀ sin(θ)   [N]
Wheel torque EACH = Fr / 2                            [N·m]
Motor torque EACH = Fr / (2Gη)                        [N·m]
```

This assumes equal force sharing by the two motors, a common wheel radius and
gear ratio, and drivetrain efficiency `η`. It omits aero drag, rotating inertia
and turning scrub. At **1 m/s²** on an ideal level surface with all resistance
omitted, `F = 1.1 N`, or **0.55 N per driven wheel**. That is an illustrative
acceleration, not a claim about the car's actual acceleration.

Illustrative dimensions ONLY, used in tests: `r = 0.03 m`, `G = 10`, `η = 0.8`:

```text
Wheel torque EACH = 1.1 × 0.03 / 2 = 0.0165 N·m
Motor torque EACH = 0.0165 / (10 × 0.8) = 0.0020625 N·m
```

Do not use these example dimensions for motor sizing without measuring the car.

For front-only propulsion, grip is limited by **front axle load**, not total
weight. A rough straight-line upper bound is `Ffront ≤ μ × Nfront`; actual
turning consumes part of that tyre-force capacity and acceleration transfers
load away from the front axle. We do not know `μ` or `Nfront`.

With longitudinal wheel forces `FL` and `FR`, applied drive yaw moment is:

```text
Mz_drive = (FR − FL) × b/2    [N·m, positive LEFT]
```

Actual yaw dynamics also require yaw inertia and tyre scrub moments:
`Iz × angular_acceleration = Mz_drive + other_signed_moments`.
Neither `Iz` nor rear scrub can be derived from 1.1 kg alone. A2212/SimonK torque,
startup reliability under wheel load and current/temperature require actual
hardware testing. Lowering power to one wheel changes applied drive torque; it
does not necessarily actively slow that wheel.

## 5. Verification

`python3 test_logic.py` checks simulated heading correction, motor mismatch in
both directions, D-pad events, saved trim, preset caps, stop overrides,
rearming and a mocked main-loop drive sequence.
`python3 physics.py` reports the known mass/weight and refuses to invent geometry.
Tests use no Raspberry Pi or motors and do not establish real-world performance.

## Reference material

- [WPILib: Differential Drive Kinematics](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/differential-drive-kinematics.html)
  — conversion between chassis velocity/yaw and left/right wheel velocities;
  track width uses metres.
- [Lynch & Park, Modern Robotics §13.3.1](https://modernrobotics.northwestern.edu/nu-gm-book-resource/13-3-1-modeling-of-nonholonomic-wheeled-mobile-robots/)
  — rolling constraints; ideal differential drive uses independent wheels with
  caster supports. The fixed-axle scrub conclusion above follows from applying
  rigid-body velocity constraints to this specific chassis.

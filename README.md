# RedFormula — front differential drive (no servo)

Two independently driven **front** wheels steer the car by receiving different
ESC commands. The rear wheels are passive and **fixed facing forward**, as
confirmed for this build. Total vehicle mass is approximately **1.1 kg**.

This replaces the old rear-motor/steering-servo configuration. Both motor signal
pins stay the same; the motors now drive the front wheels. No application code
opens a servo PWM channel. `test_servo.py` has been removed.

## What this hardware can do

| Function | Implementation / limitation |
|---|---|
| Turn left | Reduce left-front command relative to right-front command |
| Turn right | Reduce right-front command relative to left-front command |
| Straight | Equal commands before individual motor trim and gyro correction |
| R2 | Ramps the base drive command up/down |
| L2 | Any input above deadzone immediately commands **both ESCs to minimum**; release R2 before releasing L2 if you want to remain stopped |
| Release R2 | Ramps drive down at `COAST_RATE`, then coasts; this is not an instant power cut |
| Circle / Square | Raise / lower the throttle cap. Green 23.8%, orange 47.6%, red 100% |
| Gyro assist | Filtered PID heading hold with extra right-motor correction when the car veers right |
| D-pad left / right | Adjust the active preset by one percentage point per tap and switch it to manual trim |
| D-pad up / down | Resume automatic trim / clear this preset and resume learning |
| PAD INHIBITED after a brief loop delay | Both motor commands ramp down together. Release both triggers after zero drive to rearm |
| Controller loss, invalid input, long or repeated loop delay | Immediate zero drive, then release both triggers to rearm |
| Reverse / stationary spin | Not implemented: existing ESC interface is forward-only |
| ABS | Removed. A yaw sensor cannot measure wheel lock; no wheel-speed feedback exists |

**Full throttle.** The car starts in green. Press Circle twice to select red.
With the default trims, centred steering and no gyro correction, holding R2
fully down ramps both ESCs to 100% command (2000 µs). Steering and gyro
corrections can reduce one motor's command. Actual wheel speed is unmeasured.

**Releasing R2 from 100% takes about four seconds to ramp down to zero**
at the default coast rate. L2 commands zero drive immediately. The car can
still coast. Release R2 before releasing L2 to avoid reapplying throttle.

**Mechanical limitation:** fixed front AND rear wheels cannot follow a curved
path without sideways tyre slip. This is skid steering, not Ackermann steering
and not an ideal two-wheel-plus-caster robot. Rear-wheel scrub can make the car
resist turns or overload/stall the drive. Software cannot guarantee a turn
radius, traction or motor adequacy from the mass alone. Do not treat the ideal
kinematic equations in [CALCULATIONS.md](CALCULATIONS.md) as measured performance.

**Zero drive is not guaranteed physical braking.** With a coasting ESC the car
keeps rolling. With an ESC configured for braking, minimum throttle may apply
its own brake. This code does not assume that feature or pulse propulsion to
imitate ABS. Likewise, an unpowered inner motor need not be stationary.

## Wiring

Left and right refer to the view from behind the car, looking forward.
Use the **physical pin** column to locate wires on the Raspberry Pi 5
[40-pin header](https://pinout.xyz/). The **BCM GPIO** column gives the signal
numbers used by the Pi. For example, GPIO 12 is on physical pin 32.

| Device | Wire or terminal | BCM GPIO | Physical pin | Function |
|---|---|---|---:|---|
| Left front ESC | Signal | **GPIO 12** | **32** | PWM channel 0 |
| Left front ESC | Ground | — | 34 | GND |
| Right front ESC | Signal | **GPIO 18** | **12** | PWM channel 2 |
| Right front ESC | Ground | — | 14 | GND |
| MPU6050 gyro | VCC | — | 1 | 3.3 V |
| MPU6050 gyro | GND | — | 6 | GND |
| MPU6050 gyro | SDA | **GPIO 2** | **3** | I²C data |
| MPU6050 gyro | SCL | **GPIO 3** | **5** | I²C clock |

**MPU6050 setup.** [config.py](config.py) enables gyro assist by default and
uses I²C bus `1` at address `0x68`. Keep [AD0 low](https://learn.adafruit.com/mpu6050-6-dof-accelerometer-and-gyro/pinouts)
for this address. If the module already pulls AD0 low, no extra wire is needed.
Leave XDA, XCL and INT unconnected. To check the sensor with motor power
disconnected, keep the car still and run `sudo python3 test_imu.py` after setup.

**Other connections**

- Connect each A2212 motor's three phase wires to its own front ESC.
- **Leave both red ESC BEC wires disconnected and insulate each separately.**
  Do not parallel the BEC outputs.
- Disconnect the old steering servo signal and supply. The two front motors steer the car.
- Pair the DualSense Edge over Bluetooth. It uses no GPIO pins.
- Power the Pi through USB-C with a suitable regulated 5 V supply. Never connect raw LiPo voltage to the Pi.

The battery feeds the two ESCs and the Pi's regulator. Join signal grounds.
Use wiring, connectors, fusing and a battery rated for the **measured combined
current**; neither 1.1 kg mass nor the ESC's rating proves the required current.
The configured pack is standard 3S LiPo: 11.1 V nominal, **12.6 V fully charged**.
Verify that the actual motors, ESCs and regulator support that voltage.

Both wheels must rotate to propel the car forward. If one is reversed,
disconnect the battery and exchange any two of that motor's three phase wires.
Never reverse battery polarity. Mount the gyro flat, away from motor vibration;
turning the car left by hand must give positive yaw.

## Install or update

This package was based on upstream commit `c3bb81d`.

For an existing installation, stop the service before replacing files:

```bash
sudo systemctl stop f1car
```

Copy **all** the new files into your existing `~/f1car` folder, including
`actuators.py`, `physics.py` and `tests/`. Keep your old configuration as a backup
and transfer measured settings manually; do not overwrite the new `config.py`
with the old servo configuration. Delete the obsolete `test_servo.py` if updating
in place. With the supplied zip, extracting `f1car/` in your home directory does
this for the changed/new files; it does not automatically delete old files.

For a fresh Raspberry Pi OS Lite (64-bit) installation, enable SSH, connect over
Wi-Fi, then install dependencies:

```bash
sudo apt update
sudo apt install -y python3-evdev python3-smbus i2c-tools unzip
cd ~
unzip RedFormula_Front_Drive.zip
cd ~/f1car
```

### Hardware setup

```bash
sudo raspi-config nonint do_i2c 0
bash setup_pwm.sh
sudo reboot
```

The existing four-channel Pi 5 overlay is retained because the right ESC uses
**channel 2**, GPIO18. Only channels 0 and 2 are driven by the application.
Check that `dtoverlay=pwm-pi5` applies under `[all]` in
`/boot/firmware/config.txt`, and the old `pwm-2chan` overlay is absent.
If you already installed this overlay, no wiring/pin migration is needed.

### Pair DualSense Edge

Run `bluetoothctl`, then:

```text
power on
agent on
default-agent
scan on
```

Hold **Create + PS** until the controller flashes. Use its actual Bluetooth
address with `pair`, `trust` and `connect`; then `scan off` and `exit`.

## Verify before driving

First run these **without motor power**:

```bash
cd ~/f1car
python3 test_logic.py
python3 physics.py
sudo python3 check_pwm.py
sudo python3 test_controller.py
sudo python3 test_imu.py
```

`test_logic.py` runs only hardware-free tests. Do not use broad test discovery
across the repository root: the separate interactive hardware scripts are not
unit tests. `test_imu.py` requires the car to stay still for calibration; check
left yaw is positive. Set `YAW_SIGN = -1` if the sensor is mounted oppositely.

Lift **all wheels** for motor checks, secure the car, and keep clear of spinning
parts. Remove propellers if any are fitted. First calibrate both ESCs according
to their actual firmware's procedure, with the battery disconnected at the start:

```bash
sudo python3 calibrate_esc.py
sudo python3 test_motor.py
```

The motor test ramps the LEFT FRONT motor, then the RIGHT FRONT, to 10% command.
Endpoint calibration does **not** guarantee equal RPM under equal commands.
Bench-check steering under `main.py`: left stick must favour the right-front
motor, and right stick must favour the left-front motor. With no R2 command,
steering alone produces no drive. Confirm L2, controller disconnection and Ctrl+C
all request zero drive. Then do short floor tests at the lowest preset to check
scrub, straight tracking, current and motor/ESC temperature.

```bash
sudo python3 main.py
# Optional, without gyro:
sudo python3 main.py --no-imu
```

Keep still at startup. **Release both triggers** after startup or reconnection to
enable driving.

### Straight-line alignment

The gyro test and the driver both invert X and Y once. Z is unchanged.
With the board flat, the car uses Z for yaw. A right turn should give
negative yaw. With automatic trim enabled, hold R2 steady and centre the
stick. Every **0.01 seconds** of qualifying right drift increases the right
motor correction by **5 percentage points**, from 0% to 5% to a maximum
of 10%. The correction holds when yaw settles. If the car pulls left, it
steps back down. After the first step down on a straight, the gyro controller
handles small errors until it calls for at least half a step of correction.

The 100 Hz loop can reach 10% in two qualifying cycles. A brief gyro spike
can trigger a step. The ESCs use 50 Hz PWM, so the intermediate 5% command
may pass before the next pulse. Test in green first. If the car weaves,
increase `RIGHT_BOOST_INTERVAL` or set `RIGHT_BOOST_MAX = 0` to disable steps.

For example, a 20% right command becomes 21% at the first step and
22% at the second, before the preset cap. At the cap the mixer can reduce
the left command while keeping the right at the limit.

**Steering takes priority.** Moving the stick outside the deadzone clears the
step and gyro assist immediately. Centring it starts a new heading hold.
Releasing R2, L2 braking, losing the gyro or pad, changing presets or adjusting
trim also clears the step. The step only lasts for the current straight and
is never written to disk. D-pad Left or Right selects manual trim and turns off
automatic steps for that preset. Press D-pad Up to resume automatic correction.

#### Check the correction without powering the motors

Use the updated repository. Older versions of `main.py` ignored unknown
arguments. Disconnect motor power and stop the service before testing.

```bash
sudo systemctl stop f1car
git pull --ff-only && python3 test_logic.py && sudo python3 main.py --dry-run
```

Wait for calibration and release both triggers. Check for `[PREVIEW]`.
This mode reads the real controller and gyro without opening PWM or saving
trim changes. Select automatic trim with D-pad Up. Hold R2 about a third
down in green, centre the stick and rotate the chassis slowly to the right
by hand. Look for `track=hold`, negative `yaw` and `Rboost` rising to 10%.
The 4 Hz status display may skip 5%. Hold the car still to see the correction
stay in place. Move the stick left or right to see `track=steering` with
zero boost and assist. Press Ctrl+C to exit.

If `track=steering` appears while the stick is centred, check the raw
`stick` reading against `STICK_DEADZONE`. If `track=no-imu` appears, check
the calibration and I²C messages. If the readings and commands are correct
but the car keeps pulling right, verify that the left and right ESCs drive
the expected wheels, then check tyre size, rear alignment and rolling drag.

#### Tune each preset

1. Stop the service and disconnect motor power. Run `sudo python3 test_imu.py`.
   Keep the car still for calibration. Turn the car left by hand and check
   for **positive yaw**, then right for **negative yaw**. Correct `YAW_AXIS`
   or `YAW_SIGN` in `config.py` if needed. The test and driver use the same
   sensor settings. If calibration is unstable, restart with the car still.
2. Use `sudo python3 test_controller.py` to check that the stick rests at
   centre and each D-pad tap produces one action. Quit both tests before driving.
3. Start in green on a flat, clear surface. Leave the left stick centred and
   hold a steady R2 position. The controller learns a separate correction for
   each speed preset. A short run may end before learning starts.
4. If the car **pulls left**, tap **right** to reduce the right motor.
   If it **pulls right**, tap **left** to reduce the left motor. Check one
   change at a time. This locks the current preset's trim while keeping
   gyro heading hold active. Up resumes learning from that value. Down
   clears only the selected preset and resumes learning.

The PID uses filtered yaw rate and accumulated heading error since the last
turn. It resets on steering input, a preset or trim change, low drive, loss
of gyro data, braking or inhibition. No extra boost is applied after mixing.
All drive commands stay within the active preset cap.

By default, heading hold starts above 3% base command. Learning requires
at least 0.50 seconds of steady straight drive at 3.5% base command or more.
It pauses on high yaw, saturated assist, an invalid gyro reading or while
a right correction is building or held.
The adjustment is limited to one percentage point per second
and 10% total per preset. Learning cannot distinguish motor imbalance from
a sloping surface, tyre slip or gyro bias. Reset a bad correction with Down.

The log shows `heading` in degrees, `assist`, signed `trim` and the current
mode. Positive trim favours a right turn. `manual` locks the trim, `auto`
permits learning, and `fixed` means learning is unavailable. With `--no-imu`,
saved trims and manual adjustments still work. The Pi saves changed trims and
manual locks to `alignment.json` beside `main.py` after zero drive or a clean
stop. This local file is ignored by Git. Let the driver stop before powering off.

### PAD INHIBITED

With the controller connected, a single loop interval over 100 ms and under
200 ms starts a gradual slowdown. **The motors can still receive power while
the display says INHIBITED.** Both commands fall in proportion to their last
values, reaching zero in 0.6 seconds including the delay. For example, after
a 120 ms gap, each command drops to 80% of its previous value and ramps down
over the remaining 480 ms. New steering, gyro corrections and R2 input cannot
increase either output. Once both commands reach zero, release both triggers
to rearm.

L2, controller loss (`NO-PAD`), invalid control inputs, a gap of 200 ms or
longer, or another overrun during the ramp immediately command zero drive.
Startup and reconnection never restore previous motor commands.

The software detects a delay only when the loop resumes. A hung process/Pi,
stale controller device or retained hardware PWM can keep its last command;
a physical power disconnect and a suitably designed independent watchdog are
needed for stronger protection. A controller event device's reported
connection status is not a guaranteed real-time radio heartbeat.

## Tuning

All settings live in `config.py`.

| Setting | Meaning |
|---|---|
| `DIFFERENTIAL_GAIN = 0.60` | At full stick, raw commands have ratio 1.6:0.4 (4:1). Initial tuning choice, not derived from mass |
| `LEFT_MOTOR_TRIM`, `RIGHT_MOTOR_TRIM` | Global motor multipliers applied in addition to the per-preset D-pad trim. Leave both at 1.00 for a fresh alignment. |
| `RIGHT_BOOST_STEP`, `RIGHT_BOOST_MAX` | Right multiplier step and cap. Set the cap to 0 to disable the steps. |
| `RIGHT_DRIFT_DPS`, `RIGHT_BOOST_INTERVAL` | Minimum filtered yaw rate (0.5°/s) and qualifying drift duration per step (0.01 s by default, configurable from 0.01 to 5 s). |
| `LOW_SPEED_PID_GAIN` | Multiplier at low drive. Fades to 1 at 50% base command. Set to 1 for fixed gains. |
| `ASSIST_MIN_SPEED`, `TRIM_MIN_CMD` | Minimum base throttle for heading hold and learning. These are command fractions, independent of the selected preset. |
| `TRIM_STEP`, `TRIM_LIMIT` | Manual step and maximum per-preset reduction |
| `AUTO_TRIM_ENABLED`, `TRIM_LEARN_DELAY_S`, `TRIM_LEARN_RATE` | Enable automatic trim and set its steady-drive delay and maximum change per second |
| `ACCEL_RATE` | Base-command rise in fraction per second, not m/s² |
| `COAST_RATE` | Base-command fall in fraction per second. At the lowest cap, full R2 release takes roughly 0.95 s to reach zero command; physical coasting is additional |
| `INHIBIT_RAMP_S = 0.60` | Slowdown duration in seconds for a brief loop delay, including the delay itself. Set to 0 for immediate zero drive. Maximum 1 second. |
| `STEER_EXPO` | Increase towards 0.3 for less sensitivity near stick centre |
| `ASSIST_KP`, `ASSIST_KI`, `ASSIST_KD`, `ASSIST_MAX` | Heading error, accumulated error, yaw rate and steering limit. Learning uses the integral term and requires a positive KI. |
| `YAW_FILTER_TAU_S` | Gyro low-pass time constant, 0.04 s by default. Larger values smooth more and respond more slowly. |
| `RPM_CALIBRATION` | Empirical command multiplier; does not create a true RPM limiter |
| `CAR_MASS_KG = 1.1` | Used for engineering calculations, not to fabricate a throttle-to-speed model |
| Geometry / front-weight fields | Left `None` until measured; controller does not require invented dimensions |

The mixer scales both commands by a common factor when either would exceed the
cap. Trim is included **before** this scaling. Lowering the preset clamps both
motors on the next update. The ESC deadband can change the ratio at very low
commands, and ESC response/load can change the actual speed ratio at any power.

## Autostart (after successful manual tests)

### Enable autostart

On the Raspberry Pi, open the project folder containing `main.py`. If you
cloned the repository with Git, update it first. Skip this step for a ZIP
download.

```bash
git pull --ff-only
```

Run the installer once. It detects the project folder and enables
`f1car.service` to run `main.py` at every boot without a login.

```bash
sudo python3 setup_autostart.py
systemctl is-enabled f1car
```

The installer checks for `smbus` and `evdev` and saves a numbered backup when
replacing a different service file. It does not start or restart the driver.
The service runs the code in this folder as root, so restrict write access to
trusted users. Rerun the installer if you move the folder.

### Reboot and check status

Once the command above prints `enabled`, **disconnect motor power** for the
first reboot. Keep the car still during startup for gyro calibration.

```bash
sudo reboot
```

After the Pi restarts, reconnect over SSH or open a terminal. Look for
`active (running)` in the service status. Press `q` to exit the status view.

```bash
sudo systemctl status f1car
sudo journalctl -u f1car -b -n 30
```

### Stop or disable autostart

Before manual motor tests or running another copy of `main.py`, stop the
service for this boot.

```bash
sudo systemctl stop f1car
```

To stop it now and disable automatic startup on future boots, run

```bash
sudo systemctl disable --now f1car
```

The service runs `emergency_stop.py` after exit and may restart after failure.
Restarting always requires neutral triggers.
The stop helper attempts both ESCs independently, even if one output fails.
It cannot guarantee a stopped vehicle or recover from hardware/power failure.

## Files and validation

- `control.py`: differential mixer, PID heading hold, automatic trim, ramp and inhibit/rearm logic.
- `alignment.py`: per-preset trim, manual locks and local storage.
- `actuators.py`: two ESC pulse outputs, stop handling and command deadband.
- `main.py`: controller → gyro → control → two front ESCs.
- `physics.py`, `CALCULATIONS.md`: explicit units, ideal equations and limitations.
- `tests/`, `test_logic.py`: simulated drift, gyro, D-pad, trim storage, output limits and drive-loop tests.
- `controller.py`, `imu.py`: gamepad and MPU6050 drivers.
- `pwm.py`, overlay and setup script: existing Pi 5 hardware PWM backend.

Software tests validate equations and command behaviour. Raspberry Pi timing,
ESC behaviour, available motor torque, skid steering, stopping distance and
thermal performance remain unverified on the physical car.

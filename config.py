"""RedFormula: two independently driven FRONT wheels, fixed passive rear wheels.
All units are SI unless a name explicitly says RPM, degrees or microseconds.
ESC commands are open-loop throttle fractions, NOT measured wheel speeds.
"""

# Vehicle: supplied mass; measure the other values before using physics.py.
CAR_MASS_KG = 1.1
FRONT_TRACK_M = None       # centre-to-centre distance between front tyres
WHEEL_RADIUS_M = None      # loaded rolling radius
GEAR_RATIO = None          # motor revolutions / wheel revolution (1 = direct)
WHEELBASE_M = None         # front axle to rear axle
FRONT_WEIGHT_FRACTION = None  # front axle scale reading / total mass

# Existing A2212 1000 KV motors and two forward-only SimonK ESCs.
MOTOR_KV = 1000
BATTERY_CELLS = 3
CELL_VOLTAGE = 3.7         # nominal, for reference only
CELL_MAX_VOLTAGE = 4.2     # standard fully charged LiPo; used for throttle estimate
# Red uses the same no-load estimate as CarController, giving a 100% cap
# with the default RPM_CALIBRATION. Actual motor RPM depends on load.
RPM_LEVELS = [3000, 6000, MOTOR_KV * BATTERY_CELLS * CELL_MAX_VOLTAGE]
START_LEVEL = 0
RPM_CALIBRATION = 1.0      # empirical multiplier; cannot replace speed feedback

# Preserve the original two motor signal connections. No servo output.
PWM_CHIP = None
ESC_LEFT_CHANNEL = 0       # LEFT FRONT ESC: GPIO12, physical pin 32
ESC_RIGHT_CHANNEL = 2      # RIGHT FRONT ESC: GPIO18, physical pin 12
PWM_FREQUENCY_HZ = 50
ESC_MIN_US = 1000          # zero drive; coast unless the actual ESC has braking
ESC_MAX_US = 2000
ESC_ARM_SECONDS = 3.0
ESC_START_DEADBAND = 0.02   # below this command, send ESC_MIN_US

# Differential steering. Positive stick = right => left motor faster.
# split = gain * steer; L = base*(1+split), R = base*(1-split).
# Both outputs are scaled TOGETHER if either exceeds the selected cap.
DIFFERENTIAL_GAIN = 0.60    # starting tuning value, NOT calculated from mass
LEFT_MOTOR_TRIM = 1.00
RIGHT_MOTOR_TRIM = 1.00    # pulls LEFT with assist off -> reduce slightly
RIGHT_BOOST_STEP = 0.05      # +5 percentage points of the right multiplier per step
RIGHT_BOOST_MAX = 0.10       # two steps, always subject to the selected throttle cap
RIGHT_BOOST_INTERVAL = 0.01  # 10 ms per step, one nominal control cycle at 100 Hz
RIGHT_DRIFT_DPS = 0.5        # minimum filtered yaw rate in degrees per second

# Each speed preset has an additional signed trim. Positive reduces the right.
TRIM_STEP = 0.01           # one percentage point per D-pad tap
TRIM_LIMIT = 0.10          # maximum reduction on either side
AUTO_TRIM_ENABLED = True
TRIM_MIN_CMD = 0.035       # green mode at roughly 18% R2
TRIM_LEARN_DELAY_S = 0.50  # minimum steady, centred drive before learning
TRIM_LEARN_RATE = 0.010    # maximum change per second

# DualSense Edge over Bluetooth.
CONTROLLER_NAME_MATCH = "DualSense"
AXIS_STEER = "ABS_X"
AXIS_BRAKE = "ABS_Z"
AXIS_THROTTLE = "ABS_RZ"
BUTTON_SPEED_UP = "BTN_EAST"
BUTTON_SPEED_DOWN = "BTN_WEST"
STICK_DEADZONE = 0.06
TRIGGER_DEADZONE = 0.04
STEER_EXPO = 0.0

# Command ramp rates, fraction/second; these are NOT acceleration in m/s^2.
ACCEL_RATE = 1.2
COAST_RATE = 0.25           # R2 release ramps down drive, then coasts
# L2 or detected controller loss bypasses ramps: both ESCs get zero drive.
# No synthetic ABS: yaw is not wheel-slip measurement.

# Gyro straight-line correction through the same differential mixer.
ASSIST_ENABLED = True
ASSIST_KP = 0.010           # steering fraction / degree
ASSIST_KI = 0.002           # steering fraction / (degree * second)
ASSIST_KD = 0.002           # steering fraction / (degree/second)
ASSIST_MAX = 0.15
ASSIST_MIN_SPEED = 0.03     # above the ESC deadband, including light R2 in green
LOW_SPEED_PID_GAIN = 1.75   # strongest at light throttle, fades to 1 by half command
YAW_FILTER_TAU_S = 0.04    # first-order low-pass time constant
I2C_BUS = 1
IMU_ADDRESS = 0x68
YAW_AXIS = 2
YAW_SIGN = 1                # positive yaw MUST mean turning left
GYRO_CAL_SECONDS = 2.0

LOOP_HZ = 100
MAX_LOOP_DT_S = 0.10        # inhibit above this interval, cut drive at twice it
INHIBIT_RAMP_S = 0.60       # includes the first late interval; 0 disables the ramp
STATUS_PRINT_HZ = 4

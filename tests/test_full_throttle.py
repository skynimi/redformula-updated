"""Exercise the default drive presets without opening any hardware."""
import unittest

import config
from actuators import motor_to_us
from control import CarController


class FullThrottleTests(unittest.TestCase):
    def setUp(self):
        self.car = CarController(config)
        self.now = 0.0
        self.tick(throttle=0)  # Release both triggers to arm.

    def tick(self, throttle=1, steer=0, brake=0, connected=True, yaw=0):
        dt = 1 / config.LOOP_HZ
        self.now += dt
        return self.car.update(steer, throttle, brake, connected, yaw, True, dt, self.now)

    def reach_top(self):
        self.car.change_level(1)
        self.car.change_level(1)
        for _ in range(config.LOOP_HZ):
            out = self.tick()
        return out

    def test_default_presets_and_full_pulses(self):
        self.assertAlmostEqual(self.car.max_cmd(), 3000 / 12600)
        self.car.change_level(1)
        self.assertAlmostEqual(self.car.max_cmd(), 6000 / 12600)
        self.car.change_level(1)
        self.assertEqual(self.car.max_cmd(), 1.0)
        self.assertLess(self.tick().speed_cmd, 1.0)
        for _ in range(config.LOOP_HZ):
            out = self.tick()
        for command in (out.motor_left, out.motor_right):
            self.assertEqual(command, 1.0)
            self.assertEqual(motor_to_us(command, config), config.ESC_MAX_US)

    def test_steering_gyro_and_downshift_at_full_throttle(self):
        self.reach_top()
        turn = self.tick(steer=1)
        self.assertEqual(turn.motor_left, 1.0)
        self.assertLess(turn.motor_right, turn.motor_left)
        corrected = self.tick(yaw=10)
        self.assertLess(corrected.motor_right, corrected.motor_left)
        self.assertLessEqual(corrected.motor_left, 1.0)
        self.car.change_level(-1)
        out = self.tick()
        self.assertLessEqual(max(out.motor_left, out.motor_right), 6000 / 12600)

    def test_zero_drive_and_rearm(self):
        self.reach_top()
        braking = self.tick(brake=1)
        self.assertEqual((braking.motor_left, braking.motor_right), (0, 0))
        self.reach_top()
        lost = self.tick(connected=False)
        self.assertEqual((lost.motor_left, lost.motor_right), (0, 0))
        self.assertTrue(self.tick().inhibited)

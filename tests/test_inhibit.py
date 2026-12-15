"""Connected-pad slowdown and stop overrides, with no GPIO access."""
import unittest
from unittest.mock import patch

import config
from control import CarController


class InhibitTests(unittest.TestCase):
    def setUp(self):
        duration = patch.object(config, "INHIBIT_RAMP_S", .60)
        duration.start()
        self.addCleanup(duration.stop)
        self.car = CarController(config)
        self.car.change_level(2)
        self.now = 0.0

    def tick(self, dt=.01, throttle=1, steer=0, brake=0, connected=True, yaw=0):
        self.now += dt
        return self.car.update(steer, throttle, brake, connected, yaw, True, dt, self.now)

    def moving(self, steer=0):
        self.tick(throttle=0)
        for _ in range(100):
            out = self.tick(steer=steer)
        return out

    def assert_stopped(self, out):
        self.assertTrue(out.inhibited)
        self.assertEqual((out.speed_cmd, out.motor_left, out.motor_right), (0, 0, 0))

    def test_ramp_counts_late_interval_and_requires_neutral_after_stop(self):
        initial = self.moving()
        out = self.tick(dt=.12)
        self.assertTrue(out.inhibited)
        self.assertAlmostEqual(out.motor_left, initial.motor_left * .8)
        self.assertAlmostEqual(out.motor_right, initial.motor_right * .8)
        for _ in range(47):
            previous = out
            out = self.tick()
            self.assertTrue(out.inhibited)
            self.assertLess(out.motor_left, previous.motor_left)
            self.assertGreater(out.motor_left, 0)
        self.assert_stopped(self.tick())
        self.assert_stopped(self.tick())
        self.tick(throttle=0)
        self.assertGreater(self.tick().motor_left, 0)

    def test_no_new_steering_or_assist_during_ramp(self):
        initial = self.moving(steer=1)
        out = self.tick(dt=.11, steer=-1, throttle=0)
        self.assertLess(out.motor_left, initial.motor_left)
        self.assertLess(out.motor_right, initial.motor_right)
        self.assertAlmostEqual(out.motor_right / out.motor_left,
                               initial.motor_right / initial.motor_left)
        self.car.change_level(-2)
        low = self.tick(yaw=100)
        self.assertEqual(low.assist, 0)
        self.assertLessEqual(max(low.motor_left, low.motor_right), self.car.max_cmd())
        self.car.change_level(2)
        self.assertLess(self.tick().motor_left, low.motor_left)

    def test_stop_overrides_cancel_the_ramp(self):
        for fault in (dict(brake=1), dict(connected=False), dict(steer=float("nan")),
                      dict(dt=.11), dict(dt=0), dict(dt=-.01)):
            with self.subTest(fault=fault):
                self.moving()
                self.assertGreater(self.tick(dt=.11).motor_left, 0)
                self.assert_stopped(self.tick(**fault))
                self.assert_stopped(self.tick())

    def test_no_ramp_when_stationary_or_after_a_long_stall(self):
        self.assert_stopped(self.tick(dt=.11))
        self.moving()
        self.assert_stopped(self.tick(dt=.2))
        self.assert_stopped(self.tick(dt=.11))
        self.moving()
        self.assert_stopped(self.tick(dt=.11, brake=1))

    def test_configured_duration_includes_the_delay(self):
        with patch.object(config, "INHIBIT_RAMP_S", .22):
            initial = self.moving()
            out = self.tick(dt=.11)
            self.assertAlmostEqual(out.motor_left, initial.motor_left / 2)
            self.assertAlmostEqual(out.motor_right, initial.motor_right / 2)
            self.tick(dt=.09)
            self.assert_stopped(self.tick(dt=.02))

    def test_zero_duration_and_invalid_settings(self):
        with patch.object(config, "INHIBIT_RAMP_S", 0):
            self.moving()
            self.assert_stopped(self.tick(dt=.11))
        for seconds in (-1, 1.1, float("nan")):
            with patch.object(config, "INHIBIT_RAMP_S", seconds):
                with self.assertRaises(ValueError):
                    CarController(config)

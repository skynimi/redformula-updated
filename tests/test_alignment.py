"""Hardware-free straight tracking, trim, and persistence tests."""
import json
import math
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import config
from alignment import Alignment
from control import CarController


class TrackingTests(unittest.TestCase):
    def setUp(self):
        self.car = CarController(config)
        self.now = 0
        self.tick(throttle=0)

    def tick(self, yaw=0, throttle=1, steer=0, brake=0, connected=True, imu=True, dt=.01):
        self.now += dt
        return self.car.update(steer, throttle, brake, connected, yaw, imu, dt, self.now)

    def test_corrects_both_directions_and_resets_on_turn(self):
        for yaw in (10, -10):
            for _ in range(35):
                out = self.tick(yaw, throttle=.30)
            self.assertGreater((out.motor_left - out.motor_right) * yaw, 0)
            self.assertGreater(min(out.motor_left, out.motor_right), 0)
            self.assertLessEqual(max(out.motor_left, out.motor_right), self.car.max_cmd())
            self.assertEqual(self.tick(yaw, steer=1).assist, 0)
            self.assertEqual(self.car.heading, 0)
            self.assertEqual(self.car.filtered_yaw, 0)

    def test_filter_reduces_alternating_noise_and_limits_assist(self):
        for i in range(200):
            self.tick(20 if i % 2 else -20)
        self.assertLess(abs(self.car.filtered_yaw), 4)
        for _ in range(200):
            out = self.tick(240)
            self.assertLessEqual(abs(out.assist), config.ASSIST_MAX)
            self.assertLessEqual(max(out.motor_left, out.motor_right), self.car.max_cmd())
        self.assertFalse(self.car.alignment.dirty)

    def test_bad_sensor_and_stops_clear_heading(self):
        for event in (dict(imu=False), dict(yaw=math.nan), dict(brake=1),
                      dict(dt=.12), dict(connected=False)):
            for _ in range(100):
                self.tick(throttle=0)
            for _ in range(40):
                self.tick(yaw=4)
            self.assertGreater(self.car.heading, 0)
            self.assertEqual(self.tick(**event).assist, 0)
            self.assertEqual(self.car.heading, 0)
            self.assertEqual(self.car.filtered_yaw, 0)

    def test_trim_pauses_during_turns_changes_and_coasting(self):
        for i in range(300):
            self.tick(2, steer=.5)
            self.tick(2, throttle=.9 if i % 2 else .4)
        # Let R2 settle for less than the configured learning window.
        for _ in range(int(config.TRIM_LEARN_DELAY_S * config.LOOP_HZ) - 1):
            self.tick(2)
        self.assertFalse(self.car.alignment.dirty)
        for _ in range(100):
            self.tick(2, throttle=0)
        for _ in range(200):
            self.tick(2, imu=False)
        self.assertFalse(self.car.alignment.dirty)

    def test_light_green_throttle_corrects_right_pull_and_learns(self):
        for _ in range(200):
            out = self.tick(-.4, throttle=.20)
        self.assertGreater(out.speed_cmd, config.TRIM_MIN_CMD)
        self.assertLess(out.speed_cmd, .05)
        self.assertEqual(out.tracking, "hold")
        self.assertLess(out.assist, 0)
        self.assertGreater(out.motor_right, out.motor_left)
        self.assertLess(self.car.alignment.offsets[0], 0)
        self.assertEqual(self.car.alignment.offsets[1:], [0, 0])

    def test_right_boost_steps_holds_and_respects_caps(self):
        self.assertEqual(config.RIGHT_BOOST_INTERVAL, .01)
        for level in range(3):
            self.car.change_level(level - self.car.level)
            for _ in range(100):
                out = self.tick()
            self.assertEqual(out.motor_right, out.motor_left)
            for expected in (.05, .10, .10):
                step = self.tick(yaw=-6)
                self.assertEqual(step.right_boost, expected)
                self.assertGreater(step.motor_right, step.motor_left)
                self.assertAlmostEqual(step.motor_right, self.car.max_cmd())
            for _ in range(100):
                self.assertEqual(self.tick().right_boost, .10)
            self.assertEqual(self.tick(brake=1).right_boost, 0)

    def test_boost_uses_elapsed_time_and_one_step_per_sample(self):
        for _ in range(100):
            self.tick()
        self.assertEqual(self.tick(-6, dt=.006).right_boost, 0)
        self.assertEqual(self.tick(0, dt=.004).right_boost, 0)
        self.assertEqual(self.tick(-6, dt=.006).right_boost, 0)
        self.assertEqual(self.tick(-6, dt=.004).right_boost, .05)
        self.assertEqual(self.tick().right_boost, .05)
        self.tick(steer=.5)
        self.assertEqual(self.tick(-6, dt=.05).right_boost, .05)
        self.assertEqual(self.tick(-6, dt=.001).right_boost, .05)
        self.assertEqual(self.tick(-6, dt=.009).right_boost, .10)

    @patch.object(config, "RIGHT_BOOST_INTERVAL", .50)
    def test_longer_interval_filters_transient_drift(self):
        for _ in range(10):
            for _ in range(40):
                self.assertEqual(self.tick(-4).right_boost, 0)
            self.assertEqual(self.tick(0).right_boost, 0)
        for _ in range(49):
            self.assertEqual(self.tick(-4).right_boost, 0)
        self.assertEqual(self.tick(-4).right_boost, .05)

    def test_throttle_ramp_and_fast_yaw_cannot_build_steps(self):
        for _ in range(18):
            self.assertEqual(self.tick(-4).right_boost, 0)
        for _ in range(150):
            self.assertEqual(self.tick(-60).right_boost, 0)

    def test_steering_has_priority_in_both_directions(self):
        for sign in (-1, 1):
            for _ in range(80):
                out = self.tick(yaw=-4, throttle=.5)
            self.assertEqual(out.right_boost, .10)
            for _ in range(100):
                turn = self.tick(steer=sign * .5, yaw=-sign * 20, throttle=.5)
                self.assertEqual(turn.tracking, "steering")
                self.assertEqual((turn.assist, turn.right_boost, self.car.heading), (0, 0, 0))
                self.assertGreater(sign * (turn.motor_left - turn.motor_right), 0)
            self.assertEqual(self.tick(throttle=.5).right_boost, 0)

    def test_right_steps_back_off_for_sustained_left_pull(self):
        for _ in range(140):
            out = self.tick(-3)
        self.assertEqual(out.right_boost, .10)
        seen = {self.tick(6).right_boost for _ in range(300)}
        self.assertEqual(seen, {0, .05, .10})

    def test_boost_reset_by_stops_sensor_loss_and_manual_lock(self):
        for event in (dict(imu=False), dict(yaw=math.nan), dict(brake=1), dict(throttle=0),
                      dict(connected=False), dict(dt=.12)):
            with self.subTest(event=event):
                self.tick(brake=1)
                self.tick(throttle=0)
                for _ in range(100):
                    out = self.tick(-3)
                self.assertGreater(out.right_boost, 0)
                self.assertEqual(self.tick(**event).right_boost, 0)
                self.assertEqual(self.tick().right_boost, 0)
        self.tick(brake=1)
        self.tick(throttle=0)
        self.car.adjust_trim("left")
        for _ in range(150):
            self.assertEqual(self.tick(-3).right_boost, 0)
        self.car.adjust_trim("auto")
        for _ in range(100):
            out = self.tick(-3)
        self.assertGreater(out.right_boost, 0)
        self.car.change_level(1)
        self.assertEqual(self.tick().right_boost, 0)

    def test_assist_diagnostics_and_neutral_bias_setting(self):
        with patch.object(config, "RIGHT_BOOST_MAX", 0):
            self.assertEqual(self.tick(throttle=0).tracking, "stopped")
            for _ in range(30):
                out = self.tick(throttle=.40)
            self.assertEqual(out.motor_left, out.motor_right)
            self.assertEqual(self.tick(steer=.1).tracking, "steering")
            self.assertEqual(self.tick(imu=False).tracking, "no-imu")
        for name, value in (("RIGHT_BOOST_STEP", -.01), ("RIGHT_BOOST_MAX", .5),
                            ("RIGHT_BOOST_INTERVAL", .009), ("RIGHT_DRIFT_DPS", 0),
                            ("TRIM_MIN_CMD", float("nan")),
                            ("LOW_SPEED_PID_GAIN", 5)):
            with patch.object(config, name, value), self.assertRaises(ValueError):
                CarController(config)

    def test_manual_lock_resume_and_independent_levels(self):
        a = self.car.alignment
        self.car.adjust_trim("right")
        for _ in range(300):
            self.tick(1)
        self.assertEqual(a.offsets, [.01, 0, 0])
        self.car.change_level(1)
        self.car.adjust_trim("left")
        for _ in range(30):
            out = self.tick()
        self.assertLess(out.motor_left, out.motor_right)
        self.assertEqual(a.offsets, [.01, -.01, 0])
        self.car.adjust_trim("reset")
        self.assertFalse(a.manual[1])
        self.car.change_level(-1)
        self.car.adjust_trim("auto")
        for _ in range(300):
            self.tick(1)
        self.assertGreater(a.offsets[0], .01)
        self.assertEqual(a.offsets[1:], [0, 0])
        for _ in range(30):
            self.car.adjust_trim("right")
        self.assertEqual(a.offsets[0], config.TRIM_LIMIT)

    def test_steps_with_closed_loop_gyro_feedback(self):
        # With each simulated preset, compare a weaker right side to a balanced car.
        for level in range(3):
            for strength in (.95, 1.0):
                with self.subTest(level=level, strength=strength):
                    self.car = CarController(config)
                    self.car.change_level(level)
                    self.tick(throttle=0)
                    yaw = angle = 0.0
                    steps = []
                    for i in range(400):
                        out = self.tick(yaw + .25 * math.sin(2 * i))
                        if not steps or steps[-1] != out.right_boost:
                            steps.append(out.right_boost)
                        # Hold each 50 Hz ESC command across two 100 Hz gyro ticks.
                        if i % 2 == 0:
                            difference = strength * out.motor_right - out.motor_left
                        yaw += .1 * (250 * difference - yaw)
                        angle += yaw * .01
                    self.assertEqual(steps, [0, .05, .10, .05] if strength < 1 else [0])
                    self.assertLess(abs(angle), .6)

    @patch.object(config, "RIGHT_BOOST_MAX", 0)
    def test_fine_trim_converges_without_coarse_steps_in_each_preset(self):
        # Simple lagged yaw model with one side 5% stronger or weaker.
        # This tests feedback direction and learning, not actual vehicle dynamics.
        for level in range(3):
            for mismatch in (-.05, .05):
                with self.subTest(level=level, mismatch=mismatch):
                    self.car = CarController(config)
                    self.car.change_level(level)
                    self.tick(throttle=0)
                    errors = []
                    for _ in range(4):
                        yaw = heading = 0.0
                        for i in range(400):
                            out = self.tick(yaw + .25 * math.sin(2 * i))
                            turn = 250 * ((1 + mismatch) * out.motor_right - out.motor_left)
                            yaw += .1 * (turn - yaw)
                            heading += yaw * .01
                        errors.append(abs(heading))
                        self.tick(brake=1)
                        self.tick(throttle=0)
                    self.assertGreater(self.car.alignment.offsets[level] * mismatch, 0)
                    self.assertLess(errors[-1], .5 * errors[0])


class StorageTests(unittest.TestCase):
    def test_round_trip_and_failed_write_preserves_old_file(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "alignment.json"
            a = Alignment(config)
            a.load(path)
            a.press(2, "left")
            a.adjust(1, .025)
            a.save(path)
            self.assertFalse(a.dirty)
            a.press(0, "right")
            with patch("alignment.os.replace", side_effect=OSError):
                with self.assertRaises(OSError):
                    a.save(path)
            self.assertTrue(a.dirty)
            b = Alignment(config)
            b.load(path)
            self.assertEqual(b.offsets, [0, .025, -.01])
            self.assertEqual(b.manual, [False, False, True])
            self.assertEqual(list(Path(folder).iterdir()), [path])

    def test_rejects_bad_trim_values(self):
        with TemporaryDirectory() as folder:
            path = Path(folder) / "alignment.json"
            a = Alignment(config)
            for invalid in (.99, math.nan, "1", True):
                path.write_text(json.dumps(dict(levels=a.levels, offsets=[invalid, 0, 0],
                                                manual=[False] * 3)))
                with self.assertRaises(ValueError):
                    a.load(path)
                self.assertEqual(a.offsets, [0, 0, 0])

"""Controller, sensor and drive-loop tests using simulated hardware."""
import contextlib
import importlib
import io
import struct
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import main
from alignment import Alignment
from imu import MPU6050


class DriveLoopTests(unittest.TestCase):
    def test_sensor_flips_xy_only_and_preserves_right_yaw(self):
        with patch.dict(sys.modules, {"smbus": Mock()}), patch("imu.time.sleep"):
            sensor = MPU6050()
            sensor.gyro_offset = [10, -20, 30]
            sensor.bus.read_i2c_block_data.return_value = struct.pack(
                ">7h", 16384, -8192, 4096, 0, 141, -282, -1280)
            accel, gyro = sensor.read()
            self.assertEqual(accel, (-1, .5, .25))
            self.assertEqual(gyro, (-1, 2, -10))
            self.assertEqual(gyro[main.cfg.YAW_AXIS] * main.cfg.YAW_SIGN, -10)

    def test_preview_never_opens_pwm_or_writes_saved_trim(self):
        pad = Mock()
        pad.read.side_effect = [(0, 0, 0, True, ["left"]), (0, .3, 0, True, []),
                                KeyboardInterrupt()]
        fake = types.SimpleNamespace(DualSense=lambda cfg: pad)
        with tempfile.TemporaryDirectory() as folder, contextlib.ExitStack() as stack:
            path = Path(folder) / "alignment.json"
            stack.enter_context(patch.object(main, "TRIM_FILE", path))
            stack.enter_context(patch.dict(sys.modules, {"controller": fake}))
            pwm = stack.enter_context(patch.object(main, "FrontDrive"))
            stack.enter_context(patch.object(main.signal, "signal"))
            stack.enter_context(patch.object(sys, "argv", ["main.py", "--dry-run", "--no-imu"]))
            log = stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
            main.main()
            pwm.assert_not_called()
            self.assertFalse(path.exists())
            self.assertIn("[PREVIEW]", log.getvalue())
            self.assertIn("[TRIM]", log.getvalue())

    def test_dpad_taps_release_and_presets(self):
        codes = types.SimpleNamespace(EV_ABS=3, EV_KEY=1, ABS_HAT0X=16, ABS_HAT0Y=17,
                                      ecodes=dict(ABS_X=0, ABS_Z=2, ABS_RZ=5,
                                                  BTN_EAST=305, BTN_WEST=308))
        fake = types.SimpleNamespace(ecodes=codes, InputDevice=Mock(), list_devices=Mock())
        with patch.dict(sys.modules, {"evdev": fake}), patch("threading.Thread.start"):
            pad = importlib.import_module("controller").DualSense(main.cfg)
            for code, value in [(16, 1), (16, 1), (16, 0), (16, 1), (16, -1),
                                (17, -1), (17, 0), (17, 1), (305, 1), (308, 1)]:
                pad._event(types.SimpleNamespace(type=3 if code < 300 else 1,
                                                 code=code, value=value))
            self.assertEqual(pad.read()[-1], ["right", "right", "left", "auto", "reset", 1, -1])
            self.assertEqual(pad.read()[-1], [])

    def test_calibration_units_and_motion_detection(self):
        with patch.dict(sys.modules, {"smbus": Mock()}), patch("imu.time.sleep"):
            sensor = MPU6050()
            for value in (131, 900):
                sensor.read_raw = Mock(side_effect=[((), (0, 0, 131)), ((), (0, 0, value))])
                with patch("imu.time.monotonic", side_effect=[0., .1, .2, .6]):
                    if value == 131:
                        self.assertEqual(sensor.calibrate(.5), [0, 0, 1])
                    else:
                        with self.assertRaises(ValueError):
                            sensor.calibrate(.5)

    def test_gyro_cannot_bypass_mixer_and_trim_saves_at_zero(self):
        neutral = (0, 0, 0, True, [])
        straight = (0, .30, 0, True, [])
        turn = (1, .30, 0, True, [])
        samples = [neutral] + [straight] * 35 + [turn, straight,
                   (0, 1, 1, True, []), (0, 1, 0, False, []), (0, 1, 0, True, []),
                   (0, 0, 0, True, [1, "left"])]
        events = iter(samples)
        # The loop samples the clock before reading the pad. Advance the clock
        # as each frame is read so the next tick sees the intended interval.
        now = .01
        def clock():
            return 0.0 if clock_mock.call_count == 1 else now

        commands = []
        def read():
            nonlocal now
            try:
                sample = next(events)
            except StopIteration:
                raise KeyboardInterrupt
            now += .12 if len(commands) == 36 else .01
            return sample

        pad = Mock()
        pad.read.side_effect = read
        sensor = Mock()
        sensor.read.return_value = ((0, 0, 1), (0, 0, 10))
        drive = Mock()
        drive.write.side_effect = lambda l, r: commands.append((l, r))
        drive.stop.return_value = []
        fake = types.SimpleNamespace(DualSense=lambda cfg: pad)
        with tempfile.TemporaryDirectory() as folder, contextlib.ExitStack() as stack:
            path = Path(folder) / "alignment.json"
            stack.enter_context(patch.dict(sys.modules, {"controller": fake}))
            stack.enter_context(patch.object(main, "TRIM_FILE", path))
            stack.enter_context(patch.object(main, "FrontDrive", return_value=drive))
            stack.enter_context(patch.object(main, "MPU6050", return_value=sensor))
            stack.enter_context(patch.object(main.cfg, "ESC_ARM_SECONDS", 0))
            stack.enter_context(patch.object(main.signal, "signal"))
            clock_mock = stack.enter_context(patch.object(main.time, "perf_counter", side_effect=clock))
            stack.enter_context(patch.object(main.time, "sleep"))
            stack.enter_context(patch.object(sys, "argv", ["main.py"]))
            stack.enter_context(contextlib.redirect_stdout(io.StringIO()))
            main.main()
            saved = Alignment(main.cfg)
            saved.load(path)
            self.assertEqual(saved.offsets, [0, -.01, 0])
            self.assertTrue(saved.manual[1])
        self.assertEqual(len(commands), len(samples))
        self.assertGreater(commands[35][0], commands[35][1])
        self.assertTrue(all(0 <= min(pair) <= max(pair) <= 3000/12600 for pair in commands))
        for before, after in zip(commands[36], commands[37]):
            self.assertAlmostEqual(after, before * .8)
        self.assertEqual(commands[38:], [(0, 0)] * 4)
        drive.stop.assert_called_once()
        sensor.bus.close.assert_called_once()

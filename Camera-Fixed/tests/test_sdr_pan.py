"""Simulated-pulse tests for the SDR pan direction and heading estimate.

These tests never touch the viewer, detector or camera. `_pulse` / `_sdr_pulse`
are replaced with recorders so the test asserts the exact motor command and the
resulting estimated heading.
"""

import importlib.machinery
import importlib.util
import sys
from unittest.mock import Mock, patch
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import droneid_web  # noqa: E402

# pan_rate=120 deg/s * pulse_speed=0.35 * pulse_seconds=0.25 = 10.5 deg/pulse
PULSE_DEG = 120.0 * 0.35 * 0.25


class RadarAdapterTests(unittest.TestCase):
    def test_radar_start_and_stop_delegate_to_shared_controller(self):
        loop = droneid_web.CameraLoop(Mock(), "http://unused.invalid")
        with patch.object(loop, "_request", return_value=b'{"owner":true}') as request:
            loop.set_enabled(True)
            self.assertTrue(loop.enabled)
            loop.set_enabled(False)
            self.assertEqual([call.args[0] for call in request.call_args_list], ["/start", "/stop"])

    def test_other_tab_keeps_ownership(self):
        loop = droneid_web.CameraLoop(Mock(), "http://unused.invalid")
        with patch.object(loop, "_request", return_value=b'{"owner":false}'):
            with self.assertRaises(ValueError):
                loop.set_enabled(True)
        self.assertFalse(loop.enabled)


def load_wired_camera():
    path = ROOT / "WiredCamera.command"
    loader = importlib.machinery.SourceFileLoader("wired_camera_test", str(path))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


class WiredCameraPanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mod = load_wired_camera()
        cls.mod.SDR_PAN_SIGN = -1.0

    def setUp(self):
        for name, value in (("fetch_motion_pose", ("home", 0, 0)), ("sdr_axis_signs", (-1.0, 1.0))):
            patcher = patch.object(self.mod, name, return_value=value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def make_worker(self):
        worker = self.mod.DetectionWorker()
        worker.auto = True
        worker.latest = {"state": "lost"}
        worker.heading_est = 0.0
        worker.tilt_est = 0.0
        worker.last_cam = (0.0, None)
        worker.pulses = []
        worker._sdr_pulse = lambda x, y: worker.pulses.append((x, y)) or True
        worker._publish_sdr = lambda *args, **kwargs: None
        return worker

    def run_target(self, azimuth):
        target = {
            "position_time": time.time(),
            "azimuth_deg": azimuth,
            "elevation_deg": None,
            "range_m": 100.0,
        }
        camera = {"heading": 0.0, "tilt": None}
        worker = self.make_worker()
        with patch.object(self.mod, "fetch_sdr", return_value={"present": True}), patch.object(
                self.mod, "sdr_target", return_value=(target, camera)):
            worker._sdr_update(threading.Event(), True, False, None)
        return worker

    def test_right_target_negative_command_increases_heading(self):
        worker = self.run_target(10.0)
        self.assertEqual(worker.pulses, [(-0.952, 0.0)])
        self.assertAlmostEqual(worker.heading_est, 10, delta=0.01)

    def test_left_target_positive_command_decreases_heading(self):
        worker = self.run_target(350.0)
        self.assertEqual(worker.pulses, [(0.952, 0.0)])
        self.assertAlmostEqual(worker.heading_est, -10, delta=0.01)

    def test_overhead_pass_holds_pan_and_resumes_after_exit(self):
        worker = self.make_worker()
        worker.tilt_est = 82
        camera = {"heading": 0, "tilt": None}
        target = {"position_time": time.time(),"azimuth_deg": 170, "elevation_deg": 89}
        with patch.object(self.mod, "fetch_sdr", return_value={}), patch.object(
                self.mod, "sdr_target", return_value=(target, camera)):
            worker._sdr_update(threading.Event(), True, False, None)
            self.assertAlmostEqual(worker.tilt_est, 85, delta=.01)
            self.assertEqual(worker.pulses[-1][0], 0)
            target["azimuth_deg"] = 350
            worker._sdr_update(threading.Event(), True, True, [.45,.45,.55,.55])
            self.assertEqual(worker.heading_est, 0)
            for elevation in (83, None):
                target["elevation_deg"] = elevation
                worker._sdr_update(threading.Event(), True, False, None)
                self.assertTrue(worker.overhead)
                self.assertFalse(worker._last_zoom_pointed)
                self.assertEqual(worker.pulses[-1][0], 0)
            target["elevation_deg"] = 79
            worker._sdr_update(threading.Event(), True, False, None)
            self.assertFalse(worker.overhead)
            self.assertNotEqual(worker.pulses[-1][0], 0)

    def test_visible_target_never_uses_radio_and_loss_waits_three_seconds(self):
        worker = self.make_worker()
        worker.tracking_started = 100
        with patch.object(self.mod, "fetch_sdr", return_value=None) as radio, patch.object(
                self.mod.time, "monotonic", return_value=103.0):
            worker._sdr_update(threading.Event(), True, False, None)
            radio.assert_not_called()
            worker.last_visual_time = 102
        for now in (104.9, 105.0, 105.01):
            with patch.object(self.mod.time, "monotonic", return_value=now), patch.object(
                    self.mod, "fetch_sdr", return_value=None) as radio:
                worker._sdr_update(threading.Event(), True, True, [.45,.45,.55,.55])
                radio.assert_not_called()
                worker._sdr_update(threading.Event(), True, False, None)
                self.assertEqual(radio.called, now > 105)

    def test_old_visual_miss_allows_only_a_fresh_radio_fix(self):
        worker = self.make_worker()
        now = time.time()
        worker.measurement = {"detected": False, "center_hold": True, "frame_time": now - 4}
        target = {"azimuth_deg": 30, "position_time": now - 4}
        with patch.object(self.mod, "fetch_sdr", return_value={}), patch.object(
                self.mod, "sdr_target", return_value=(target, {"heading": 0})):
            worker._sdr_update(threading.Event(), True, False, None)
            self.assertEqual(worker.pulses, [])
            target["position_time"] = now
            worker._sdr_update(threading.Event(), True, False, None)
            self.assertEqual(worker.pulses, [(-1, 0)])

    def test_reversed_tilt_motor_still_increases_physical_estimate(self):
        worker = self.make_worker()
        target = {"position_time": time.time(),"azimuth_deg": 0, "elevation_deg": 20}
        with patch.object(self.mod, "fetch_sdr", return_value={}), patch.object(
            self.mod, "sdr_target", return_value=(target, {"heading": 0, "tilt": 0})
        ), patch.object(self.mod, "sdr_axis_signs", return_value=(-1, -1)):
            worker._sdr_update(threading.Event(), True, False, None)
        self.assertEqual(worker.pulses, [(0, -1)])
        self.assertAlmostEqual(worker.tilt_est, 3.5)

    def test_unknown_site_tilt_allows_pan_only(self):
        worker = self.make_worker()
        worker.last_cam = None
        target = {"position_time": time.time(),"azimuth_deg": 30, "elevation_deg": 20}
        with patch.object(self.mod, "fetch_sdr", return_value={}), patch.object(
            self.mod, "sdr_target", return_value=(target, {"heading": 0, "tilt": None})
        ):
            worker._sdr_update(threading.Event(), True, False, None)
        self.assertEqual(worker.pulses, [(-1, 0)])
        self.assertIsNone(worker.tilt_est)


class PanCommandTests(unittest.TestCase):
    def test_motor_command_sign_is_mount_specific(self):
        self.assertEqual(droneid_web.sdr_pan_command(10.0, -1.0), (-1.0, 1.0))
        self.assertEqual(droneid_web.sdr_pan_command(-10.0, -1.0), (1.0, -1.0))
        self.assertEqual(droneid_web.sdr_pan_command(1.0, -1.0), (0.0, 0.0))


if __name__ == "__main__":
    unittest.main()

"""Simulated Auto Zoom state-machine tests.

No viewer, camera or detector is contacted. `_zoom_step` is replaced with a
recorder so the tests assert the direction and restore sequence directly.
"""

import importlib.machinery
import importlib.util
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def load_wired_camera():
    path = ROOT / "WiredCamera.command"
    loader = importlib.machinery.SourceFileLoader("wired_camera_zoom_test", str(path))
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


class FakeAliveThread:
    def is_alive(self):
        return True

    def join(self, timeout=None):
        return None


class AutoZoomTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mod = load_wired_camera()

    def make_worker(self):
        worker = self.mod.DetectionWorker()
        worker.auto_zoom = False
        worker.zoom_steps = 0
        worker.zoom_restore_steps = 0
        worker.zoom_next_at = 0.0
        worker.zoom_status = "Auto Zoom off"
        worker.heading_est = 42.0
        worker.tilt_est = 7.0
        worker.pulses = []
        worker._zoom_step = (
            lambda direction, restore=False:
            worker.pulses.append((direction, restore)) or True
        )
        return worker

    def test_starts_off_and_exposes_state(self):
        worker = self.make_worker()
        snap = worker.snapshot()
        self.assertFalse(worker.auto_zoom)
        self.assertFalse(snap["auto_zoom"])
        self.assertEqual(snap["zoom_status"], "Auto Zoom off")
        self.assertEqual(snap["zoom_steps"], 0)

    def test_enable_saves_wide_fallback(self):
        worker = self.make_worker()
        result = worker.set_auto_zoom(True)
        self.assertTrue(result["ok"])
        self.assertTrue(worker.auto_zoom)
        self.assertEqual(worker.zoom_steps, 0)
        self.assertIn("fallback", result["message"])
        self.assertIn("wide view", worker.zoom_status)

    def test_pointed_target_zooms_in_one_step(self):
        worker = self.make_worker()
        worker.set_auto_zoom(True)
        worker._auto_zoom_update(False, {"azimuth_deg": 90.0}, True)
        self.assertEqual(worker.pulses, [(1.0, False)])
        self.assertEqual(worker.zoom_steps, 1)
        self.assertIn("step 1/", worker.zoom_status)
        self.assertEqual(worker.heading_est, 42.0)
        self.assertEqual(worker.tilt_est, 7.0)

    def test_stops_at_zoom_limit(self):
        worker = self.make_worker()
        worker.set_auto_zoom(True)
        for _ in range(self.mod.AUTO_ZOOM_MAX_STEPS):
            worker.zoom_next_at = 0.0
            worker._auto_zoom_update(False, {"azimuth_deg": 90.0}, True)
        count = len(worker.pulses)
        self.assertEqual(count, self.mod.AUTO_ZOOM_MAX_STEPS)
        worker.zoom_next_at = 0.0
        worker._auto_zoom_update(False, {"azimuth_deg": 90.0}, True)
        self.assertEqual(len(worker.pulses), count)
        self.assertIn("at limit", worker.zoom_status)

    def test_visible_drone_holds_zoom(self):
        worker = self.make_worker()
        worker.set_auto_zoom(True)
        worker.zoom_steps = 2
        worker._auto_zoom_update(True, {"azimuth_deg": 90.0}, True)
        self.assertEqual(worker.pulses, [])
        self.assertEqual(worker.zoom_steps, 2)
        self.assertIn("holding zoom", worker.zoom_status)

    def test_unknown_or_off_centre_target_widens(self):
        worker = self.make_worker()
        worker.set_auto_zoom(True)
        worker.zoom_steps = 2
        worker._auto_zoom_update(False, None, False)
        self.assertEqual(worker.pulses, [(-1.0, False)])
        self.assertEqual(worker.zoom_steps, 1)

        worker = self.make_worker()
        worker.set_auto_zoom(True)
        worker.zoom_steps = 2
        worker._auto_zoom_update(False, {"azimuth_deg": 90.0}, False)
        self.assertEqual(worker.pulses, [(-1.0, False)])
        self.assertEqual(worker.zoom_steps, 1)

    def test_disable_restores_original_wide_view(self):
        worker = self.make_worker()
        worker.thread = FakeAliveThread()
        worker.set_auto_zoom(True)
        worker.zoom_steps = 2
        result = worker.set_auto_zoom(False)
        self.assertFalse(worker.auto_zoom)
        self.assertEqual(worker.zoom_restore_steps, 3)
        self.assertIn("restoring", result["message"])

        worker.pulses = []
        for _ in range(3):
            worker._auto_zoom_update(
                False, {"azimuth_deg": 90.0}, True)
        self.assertEqual(worker.pulses, [(-1.0, True)] * 3)
        self.assertEqual(worker.zoom_restore_steps, 0)
        self.assertIn("wide view restored", worker.zoom_status)
        self.assertEqual(worker.heading_est, 42.0)
        self.assertEqual(worker.tilt_est, 7.0)

    def test_dashboard_has_one_toggle_and_no_manual_zoom_buttons(self):
        self.assertIn('id="auto-zoom"', self.mod.PAGE)
        self.assertNotIn("Zoom +", self.mod.PAGE)
        self.assertNotIn("data-z", self.mod.PAGE)

    def test_stop_restores_zoom_when_auto_zoom_is_on(self):
        worker = self.make_worker()
        worker.thread = FakeAliveThread()
        worker.auto_zoom = True
        worker.zoom_steps = 2
        called = []
        worker._restore_zoom_blocking = lambda steps: called.append(steps)
        worker.stop()
        self.assertEqual(called, [3])
        self.assertFalse(worker.auto_zoom)
        self.assertEqual(worker.zoom_status, "Auto Zoom off")

    def test_disable_while_detection_is_stopped_restores_immediately(self):
        worker = self.make_worker()
        worker.set_auto_zoom(True)
        worker.zoom_steps = 2
        called = []
        worker._restore_zoom_blocking = lambda steps: called.append(steps)
        worker.set_auto_zoom(False)
        self.assertEqual(called, [3])
        self.assertFalse(worker.auto_zoom)


if __name__ == "__main__":
    unittest.main()

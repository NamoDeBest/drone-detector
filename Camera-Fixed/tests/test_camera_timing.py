import io
import json
import sys
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from test_sdr_pan import load_wired_camera

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "detector"))
try:
    import drone_photo
    from PIL import Image
except ImportError:
    drone_photo = None


def request(handler_class, path, headers, body=b""):
    handler = object.__new__(handler_class)
    handler.headers = headers
    handler.path = path
    handler.rfile = io.BytesIO(body)
    handler.reply_json = Mock()
    handler.respond = Mock()
    return handler


class DashboardTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_wired_camera()

    def test_sighting_requires_a_drawable_box(self):
        for value in ("", "nan,0,1,1", ".8,0,.2,1", "2,0,3,1"):
            self.assertIsNone(self.mod.visual_box("yes", {"X-Track-Box": value}))
        self.assertEqual(self.mod.visual_box("yes", {"X-Track-Box": "-.1,.2,.5,1.1"}),
                         [0, .2, .5, 1])
        self.assertIsNone(self.mod.visual_box("yes", {"X-Track-Box": "0,0,1,1",
                                                      "X-Frame-Dropped": "1"}))

    def test_short_visual_loss_holds_zoom(self):
        worker = self.mod.DetectionWorker()
        worker.auto_zoom = True
        worker.last_visual_time = time.monotonic()
        with patch.object(worker, "_zoom_out_one") as move:
            worker._auto_zoom_update(False, None, False)
            move.assert_not_called()

    def test_second_tab_can_finish_pending_alignment(self):
        mod = self.mod
        mod.owner_session = "first"
        mod.alignment_ready = True
        second = {"X-Session": "second"}
        with patch.object(mod, "fetch", return_value=(b'{"ok":true}', None, {})) as home, patch.object(mod, "fetch_sdr", return_value={"camera": {"tilt": 17}}), patch.object(mod.DETECTION, "start") as start:
            prepare = request(mod.Handler, "/align", second)
            prepare.do_POST()
            prepare.reply_json.assert_called_once_with({"ok": True, "owner": True})
            home.assert_not_called()
            request(mod.Handler, "/stop", {"X-Session": "first"}).do_POST()
            request(mod.Handler, "/start", second).do_POST()
            start.assert_called_once_with(True, False, north_aligned=True, home_camera={"tilt": 17})

    def test_start_restores_home_tilt_before_first_coordinate(self):
        worker = self.mod.DetectionWorker()
        with patch.object(threading.Thread, "start"):
            for tilt in (17.5, 0, None):
                worker.start(north_aligned=True, home_camera={"heading": 190, "tilt": tilt})
                self.assertEqual(worker.snapshot()["sdr_pose"]["tilt_est_deg"], tilt)
                self.assertEqual(worker.heading_est, 0)

    def test_stop_during_home_cannot_restart_worker(self):
        mod = self.mod
        entering_home = threading.Event()
        release_home = threading.Event()

        def fake_fetch(port, path, *args, **kwargs):
            if path == "/track/home":
                entering_home.set()
                release_home.wait(2)
            return b'{"ok":true}', None, {}

        headers = {"X-Session": "test"}
        start = request(mod.Handler, "/start", headers)
        stop = request(mod.Handler, "/stop", headers)
        with patch.object(mod, "fetch", side_effect=fake_fetch), patch.object(mod.DETECTION, "start") as launch:
            thread = threading.Thread(target=start.do_POST)
            thread.start()
            try:
                self.assertTrue(entering_home.wait(1))
                stop.do_POST()
                self.assertIsNone(mod.owner_session)
            finally:
                release_home.set()
                thread.join(2)
            launch.assert_not_called()
            self.assertFalse(start.reply_json.call_args.args[0]["ok"])

    def test_observer_cannot_enable_zoom(self):
        mod = self.mod
        mod.owner_session = "controlling"
        body = json.dumps({"enabled": True}).encode()
        req = request(mod.Handler, "/auto-zoom", {"X-Session": "observer",
                      "Content-Length": str(len(body))}, body)
        req.do_POST()
        self.assertEqual(req.reply_json.call_args.args[1], 409)
        self.assertFalse(mod.DETECTION.auto_zoom)

    def test_radio_checked_while_first_inference_is_pending(self):
        mod = self.mod
        worker = mod.DetectionWorker()
        entered = threading.Event()
        release = threading.Event()
        checked = threading.Event()

        def slow_fetch(port, path, *args, **kwargs):
            if path == "/snap":
                return b"jpeg", None, {"X-Frame-Time": str(time.time()), "X-Frame-Id": "1"}
            entered.set()
            release.wait(2)
            return b"", None, {"X-Frame-Dropped": "1", "X-Drop-Reason": "detector busy"}

        with patch.object(mod, "fetch", side_effect=slow_fetch), patch.object(
                worker, "_sdr_update", side_effect=lambda *args: checked.set()):
            worker.start()
            try:
                self.assertTrue(entered.wait(1))
                self.assertTrue(checked.wait(1))
                release.set()
                deadline = time.monotonic() + 1
                while not worker.snapshot()["health"].get("last_drop") and time.monotonic() < deadline:
                    time.sleep(0.01)
                health = worker.snapshot()["health"]
                self.assertEqual(health["last_drop"], "detector busy")
                self.assertIsNotNone(health["camera_age"])
            finally:
                release.set()
                worker.stop()

    def test_inference_after_loss_leaves_motor_free_and_hands_back_on_sighting(self):
        mod = self.mod
        worker = mod.DetectionWorker()
        worker.measurement = {"detected": False, "frame_time": time.time() - 4}
        worker.last_visual_time = time.monotonic() - 4
        observe_only = []
        gate_free = []
        def fetch_frame(port, path, *args, **kwargs):
            if path == "/snap":
                if len(observe_only) == 2:
                    worker.stop_event.set()
                return b"jpeg", None, {"X-Frame-Time": str(time.time()),
                                       "X-Frame-Id": str(len(observe_only))}
            observe_only.append(kwargs["headers"]["X-Observe-Only"])
            available = worker.motion_gate.acquire(blocking=False)
            gate_free.append(available)
            if available:
                worker.motion_gate.release()
            return b"", "yes", {"X-Track-Box": ".4,.4,.6,.6"}

        with patch.object(mod, "fetch", side_effect=fetch_frame):
            worker._run(worker.stop_event)
        self.assertEqual(observe_only, ["1", "0"])
        self.assertEqual(gate_free, [True, False])

    def test_video_processing_continues_during_zoom(self):
        mod = self.mod
        worker = mod.DetectionWorker()
        zooming = threading.Event()
        release = threading.Event()
        observed = threading.Event()
        sequence = 0

        def camera_fetch(port, path, *args, **kwargs):
            nonlocal sequence
            if path == "/snap":
                sequence += 1
                return b"jpeg", None, {"X-Frame-Time": str(time.time()), "X-Frame-Id": str(sequence)}
            if zooming.is_set() and kwargs["headers"]["X-Observe-Only"] == "1":
                observed.set()
            return b"", "no", {}

        def hold_zoom(*args):
            zooming.set()
            release.wait(2)

        with patch.object(mod, "fetch", side_effect=camera_fetch), patch.object(
                worker, "_sdr_update"), patch.object(worker, "_auto_zoom_update", side_effect=hold_zoom):
            worker.start()
            try:
                self.assertTrue(zooming.wait(1))
                self.assertTrue(observed.wait(1))
            finally:
                release.set()
                worker.stop()

    def test_late_miss_releases_old_visual_lock_only_after_motor_is_idle(self):
        for busy in ("0", "1"):
            worker = self.mod.DetectionWorker()
            worker.measurement = {"frame_time": time.time()-2, "detected": True}
            stop = threading.Event()
            def fetch(port, path, *args, **kwargs):
                if path == "/snap":
                    if worker.health.get("last_drop"):
                        stop.set()
                    return b"jpeg", None, {"X-Frame-Id":"2", "X-Frame-Time":str(time.time())}
                return b"", None, {"X-Frame-Dropped":"1", "X-Drop-Reason":"result older than 0.8 s",
                                   "X-Visual-Observation":"no drone found", "X-Visual-Busy":busy}
            with patch.object(self.mod, "fetch", side_effect=fetch):
                worker._run(stop)
            self.assertEqual(worker.measurement is None, busy == "0")

    def test_late_track_response_after_stop_is_discarded(self):
        mod = self.mod
        worker = mod.DetectionWorker()
        entered = threading.Event()
        release = threading.Event()

        def delayed(port, path, *args, **kwargs):
            if path == "/snap":
                return b"jpeg", None, {"X-Frame-Time": str(time.time()), "X-Frame-Id": "1"}
            entered.set()
            release.wait(2)
            return b"", "yes", {"X-Track-Box": "0.1,0.1,0.3,0.3"}

        with patch.object(mod, "fetch", side_effect=delayed), patch.object(worker, "_sdr_update") as motion:
            worker.start()
            try:
                self.assertTrue(entered.wait(1))
                stopping = threading.Thread(target=worker.stop)
                stopping.start()
                self.assertTrue(worker.stop_event.wait(1))
            finally:
                release.set()
                worker.stop_event.set()
            stopping.join(2)
            self.assertFalse(stopping.is_alive())
            self.assertFalse(worker.snapshot()["detected"])
            motion.assert_not_called()

    def test_failed_wide_restore_is_reported(self):
        worker = self.mod.DetectionWorker()
        with patch.object(worker, "_zoom_hold", return_value=False):
            worker._restore_zoom_blocking(2)
        self.assertIn("unconfirmed", worker.zoom_status)

    def test_sdr_status_keeps_original_frame_timestamp(self):
        worker = self.mod.DetectionWorker()
        worker.measurement = worker.latest = {"frame_time": time.time() - 5,
                                              "detected": False}
        worker._publish_sdr("radio-only", "radio")
        self.assertEqual(worker.snapshot()["state"], "radio-only")
        self.assertGreater(worker.snapshot()["frame_age"], 4)
        self.assertFalse(worker.snapshot()["detected"])
        self.assertNotIn("state", worker.measurement)


@unittest.skipIf(drone_photo is None, "Requires detector environment")
class DetectorTests(unittest.TestCase):
    def test_reference_requires_matching_pixels_and_recent_model_box(self):
        ref = drone_photo.VisualReference()
        image = Image.new("L", (160, 90), 75)
        from PIL import ImageChops
        image.paste(Image.effect_noise((32, 32), 70), (40, 20))
        with patch.object(time, "monotonic", return_value=14):
            ref.remember(image, (40/160,20/90,72/160,52/90), .45, 10)
        shifted = ImageChops.offset(image, 8, 4)
        for i in range(200):
            stamp = 14.1 + i * 0.1
            self.assertEqual(ref.locate(shifted, stamp), (48/160,24/90,80/160,56/90))
        self.assertIsNone(ref.locate(Image.new("L", image.size, 75), stamp + .1))
        self.assertIsNone(ref.locate(shifted, stamp + 1))
        ref.reset()
        self.assertIsNone(ref.locate(shifted, stamp + .2))

    def test_slow_inference_drops_box_before_tracker_update(self):
        buf = io.BytesIO()
        Image.new("RGB", (40, 40)).save(buf, format="JPEG")
        jpeg = buf.getvalue()
        handler = request(drone_photo.Handler, "/track", {
            "Content-Length": str(len(jpeg)), "X-Frame-Time": str(time.time()-0.6),
            "X-Want-Image": "0"}, jpeg)
        tracker = Mock()
        tracker.lock = threading.Lock()
        handler.tracker = lambda: tracker

        def infer(*args, **kwargs):
            time.sleep(0.25)
            return None, True, (0.1, 0.2, 0.3, 0.4), 0.6

        with patch.object(drone_photo, "model", None, create=True), patch.object(
                drone_photo, "processor", None, create=True), patch.object(drone_photo, "annotate", infer):
            handler.do_POST()
        tracker.update.assert_not_called()
        self.assertEqual(handler.respond.call_args.kwargs["extra"]["X-Frame-Dropped"], "1")

    def test_home_request_issued_before_stop_cannot_move_camera(self):
        ptz = Mock()
        tracker = drone_photo.DroneTracker(ptz=ptz, start_controller=False)
        issued = time.time()
        tracker.stop()
        self.assertFalse(tracker.home(requested_at=issued)["ok"])
        ptz.goto.assert_not_called()


if __name__ == "__main__":
    unittest.main()

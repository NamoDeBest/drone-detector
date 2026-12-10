"""Connection errors must produce useful HTTP responses, without real hardware."""
import io
import importlib.util
import os
import threading
import unittest
import urllib.error
from pathlib import Path
from unittest.mock import Mock, patch


class ViewerErrorTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        path = Path(__file__).resolve().parents[1] / 'viewer.py'
        spec = importlib.util.spec_from_file_location('viewer_error_test', path)
        cls.viewer = importlib.util.module_from_spec(spec)
        with patch.dict(os.environ, {'CAM_PASSWORD':'test-only'}), patch.object(threading.Thread, 'start'):
            spec.loader.exec_module(cls.viewer)

    def setUp(self):
        with patch.object(threading.Thread, 'start'):
            self.viewer.FRAMES = self.viewer.Frames()

    def request_snapshot(self):
        handler = object.__new__(self.viewer.H)
        handler.path = '/snap'
        handler.send_response = Mock()
        handler.send_header = Mock()
        handler.end_headers = Mock()
        handler.wfile = io.BytesIO()
        handler.do_GET()
        return handler.send_response.call_args.args[0], handler.wfile.getvalue()

    def test_host_down_returns_one_plain_error_to_multiple_readers(self):
        with patch.object(self.viewer, 'http_get', side_effect=urllib.error.URLError(OSError(64, 'Host is down'))) as fetch:
            self.assertFalse(self.viewer.FRAMES._poll_snapshot())
            for _ in range(3):
                code, body = self.request_snapshot()
                self.assertEqual(code, 502)
                self.assertIn(b'Cannot reach camera', body)
            fetch.assert_called_once()
        self.assertEqual(self.viewer.FRAMES.snapshot()[3], 'unavailable')

    def test_stale_frame_replaced_by_new_frame_after_reconnect(self):
        self.viewer.FRAMES._publish(b'old')
        self.viewer.FRAMES.ts -= 10
        self.assertEqual(self.request_snapshot()[0], 503)
        self.viewer.FRAMES._publish(b'new')
        self.assertEqual(self.request_snapshot(), (200, b'new'))

    def test_stalled_decoder_is_reaped_and_next_connection_supplies_video(self):
        v = self.viewer
        stalled, recovered = Mock(), Mock()
        image = b'\xff\xd8\xffnew frame\xff\xd9'
        recovered.stdout.read.side_effect = [image, b'']
        with patch.object(v.os.path, 'exists', return_value=True), patch.object(
            v.subprocess, 'Popen', side_effect=[stalled, recovered]
        ), patch.object(v.select, 'select', side_effect=[
            ([], [], []), ([recovered.stdout], [], []), ([recovered.stdout], [], [])
        ]):
            v.FRAMES._run_ffmpeg()
            stalled.kill.assert_called_once()
            stalled.wait.assert_called_once()
            self.assertEqual(self.request_snapshot()[0], 503)
            v.FRAMES._run_ffmpeg()
            self.assertEqual(self.request_snapshot(), (200, image))

    def test_login_page_cannot_be_published_as_camera_image(self):
        with patch.object(self.viewer, 'http_get', return_value=b'<html>Log in</html>'):
            self.assertFalse(self.viewer.FRAMES._poll_snapshot())
        self.assertEqual(self.viewer.FRAMES.seq, 0)
        self.assertIn(b'JPEG', self.request_snapshot()[1])

    def test_upper_tilt_limit_and_downward_recovery(self):
        v = self.viewer
        with patch.object(threading.Thread, 'start'), patch.object(v, 'tilt_direction', return_value=-1), patch.object(v, 'ptz_move', return_value=200) as move, patch.object(v, 'ptz_stop', return_value=200):
            hold = v.Hold()
            self.assertEqual(hold.start(0, -0.5, 0), 409)
            move.assert_not_called()
            self.assertEqual(hold.start(0, 0.5, 0), 200)
            hold.stop()
            hold.tilt = 80
            self.assertEqual(hold.start(0, -0.5, 0), 200)
            self.assertAlmostEqual(move.call_args.args[3], 0.25, places=2)
            hold.tilt = 85
            self.assertEqual(hold.start(0.1, -0.5, 0), 409)
            self.assertFalse(hold.moving)
            self.assertEqual(hold.start(0, 0.5, 0), 200)

    def test_unverified_presets_cannot_bypass_ceiling(self):
        v = self.viewer
        with patch.object(threading.Thread, 'start'), patch.object(v, 'home_tilt', return_value=None), patch.object(v, 'ptz_goto') as goto:
            hold = v.Hold()
            self.assertEqual(hold.goto(v.HOME_PRESET), 409)
            self.assertEqual(hold.goto('auto scan'), 409)
            goto.assert_not_called()

    def test_auth_error_explains_which_password_is_required(self):
        error = urllib.error.HTTPError('http://camera/',401,'Unauthorized',{},None)
        message = self.viewer.camera_error_message(error)
        self.assertIn('camera admin password',message)
        self.assertIn('not the Mac login password',message)

    def test_successful_frame_clears_previous_error(self):
        self.viewer.FRAMES.last_error = 'Camera unavailable'
        self.viewer.FRAMES._publish(b'jpeg')
        self.assertIsNone(self.viewer.FRAMES.last_error)

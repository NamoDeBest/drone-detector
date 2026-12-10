import runpy
import unittest
from pathlib import Path
from unittest.mock import Mock, patch


class ManualHandoffTest(unittest.TestCase):
    def test_active_detection_yields_motors_to_manual_until_done(self):
        app = runpy.run_path(str(Path(__file__).resolve().parents[1] / 'WiredCamera.command'))
        control = app['Handler'].manual_control
        handler = Mock(headers={'X-Manual-Control': 'test'})
        handler.manual_mode_change = lambda enter: app['Handler'].manual_mode_change(handler, enter)
        worker = Mock(auto=True, want_annotated=False, north_aligned=True, auto_zoom=False)
        worker.thread.is_alive.return_value = True
        commands = []

        def ptz(command):
            commands.append(command['c'])
            if command['c'] == 'start':
                control(handler, 'stop')
            return True

        with patch.dict(control.__globals__, DETECTION=worker, owner_session='wired-tab',
                        viewer_ptz=ptz, fetch=Mock(return_value=(b'{"ok":true}', None, {})),
                        fetch_sdr=Mock(return_value={})):
            control(handler, 'enter')
            worker.stop.assert_called_once_with(restore_zoom=False)
            control(handler, 'right')
            self.assertEqual(commands, ['start', 'stop'])
            control(handler, 'done')
            worker.start.assert_called_once_with(True, False, True, None)
            control(handler, 'right')
            self.assertEqual(handler.reply_json.call_args.args[1], 409)
            self.assertEqual(commands, ['start', 'stop'])

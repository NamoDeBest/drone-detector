"""SDR acquisition regressions. All camera/network operations are mocked."""
import json
import math
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from test_sdr_pan import load_wired_camera, droneid_web
from test_camera_timing import drone_photo


class SiteGeometryTests(unittest.TestCase):
    def test_saved_site_is_not_used_until_confirmed_this_run(self):
        with tempfile.TemporaryDirectory() as directory:
            file = Path(directory) / 'site.json'
            file.write_text(json.dumps({'lat': 13, 'lon': 100, 'heading': 0}))
            state = droneid_web.State(10, [], 'test', camera_file=str(file))
            self.assertFalse(state.camera_public()['ready'])
            state.set_camera({'heading': 12}, save=False)
            self.assertFalse(state.camera_public()['ready'])
            state.set_camera({'lat': 14, 'lon': 101}, save=False)
            self.assertTrue(state.camera_public()['ready'])
            state.update_gps(available=True, fix=True, lat=15, lon=102,
                             checked_at=time.time(), age_s=1)
            self.assertEqual(state.camera_public()['lat'], 15)
            state.update_gps(age_s=8)
            self.assertEqual(state.camera_public()['lat'], 14)

    def test_missing_or_expired_camera_gps_age_cannot_override_site(self):
        state = droneid_web.State(10, [], 'test')
        for age, poll_age in ((None, 0), (1, 6), (4, 2), (-1, 0)):
            state.update_gps(available=True, fix=True, lat=14, lon=100,
                             checked_at=time.time()-poll_age, age_s=age)
            self.assertFalse(state.camera_public()['ready'])

    def test_unconfirmed_site_cannot_generate_a_bearing(self):
        self.assertIsNone(droneid_web.camera_relative(
            {'lat':13, 'lon':100, 'ready':False}, {'latitude':14, 'longitude':100}))

    def test_takeoff_relative_height_is_explicit_and_adjustable(self):
        camera = {'lat':13, 'lon':100}
        drone = {'latitude':13.0001, 'longitude':100, 'height_agl':10}
        self.assertIsNone(droneid_web.camera_relative(camera, drone)['elevation_deg'])
        for height in (2, 12, -2):
            camera['takeoff_height_m'] = height
            relative = droneid_web.camera_relative(camera, drone)
            self.assertEqual(relative['up_m'], 10-height)
            self.assertAlmostEqual(relative['elevation_deg'],
                math.degrees(math.atan2(10-height, droneid_web.haversine_m(13,100,13.0001,100))), delta=.05)

    def test_geodetic_altitude_uses_same_datum_and_overhead_has_no_range_floor(self):
        camera = {'lat':13, 'lon':100, 'alt':30, 'alt_datum':'msl', 'geoid':-25}
        drone = {'latitude':13, 'longitude':100, 'geodetic_altitude':6, 'height_agl':90}
        relative = droneid_web.camera_relative(camera, drone)
        self.assertEqual(relative['up_m'], 1)
        self.assertEqual(relative['elevation_deg'], 90)
        self.assertEqual(relative['up_basis'], 'geodetic')

    def test_nonfinite_config_is_rejected(self):
        for key in ('lat','lon','alt','geoid','heading','tilt','takeoff_height_m'):
            with self.subTest(key=key), self.assertRaises(ValueError):
                droneid_web.State._normalize_camera({key:float('nan')})

    def test_no_fix_keeps_last_height_for_display_only(self):
        state = droneid_web.State(10, [], 'test')
        def report(lat, lon, height):
            state.ingest(json.dumps([{'Basic ID': {'id':'test'}}, {'Location/Vector Message': {
                'latitude':lat, 'longitude':lon, 'height_agl':height}}]))
            return state.snapshot()['drones'][0]
        original = report(13, 100, 5)
        lost = report(0, 0, 0)
        self.assertFalse(lost['gps_fix'])
        self.assertIsNone(lost['position_time'])
        self.assertIsNone(lost['height_agl'])
        self.assertNotIn('relative', lost)
        self.assertEqual(lost['last_valid_position']['height_agl'], 5)
        self.assertEqual(lost['last_valid_position']['position_time'], original['position_time'])
        self.assertEqual(report(13, 100, 0)['height_agl'], 0)

    def test_invalid_drone_location_is_not_timestamped_as_a_fresh_fix(self):
        state = droneid_web.State(10, [], 'test')
        packet = [{'Basic ID':{'id':'test'}}, {'Location/Vector Message':{'latitude':0,'longitude':0}}]
        state.ingest(json.dumps(packet))
        self.assertIsNone(state.drones['test']['position_time'])


class RadioAcquisitionTests(unittest.TestCase):
    def setUp(self):
        self.mod = load_wired_camera()
        self.decode_sdr_target = self.mod.sdr_target
        self.worker = self.mod.DetectionWorker()
        self.worker.auto = True
        self.worker.heading_est = 0
        self.worker.tilt_est = 0
        self.worker.last_cam = (0, 0)
        self.worker.latest = {'state':'lost'}
        self.target = {'position_time':time.time(), 'azimuth_deg':3, 'elevation_deg':0}
        self.pulses = []
        self.worker._sdr_pulse = lambda x,y: self.pulses.append((x,y)) or True
        for name, value in (('fetch_sdr',{}), ('fetch_motion_pose',('home',0,0)),
                            ('sdr_axis_signs',(-1,-1)),
                            ('sdr_target',(self.target,{'heading':0,'tilt':0}))):
            patcher = patch.object(self.mod,name,return_value=value)
            patcher.start()
            self.addCleanup(patcher.stop)

    def update(self):
        self.worker._sdr_update(threading.Event(), True, False, None)

    def test_three_degree_error_does_not_command_ten_degree_turn_or_oscillate(self):
        for _ in range(6):
            self.update()
        self.assertEqual(len(self.pulses),1)
        self.assertAlmostEqual(self.worker.heading_est,3,delta=.01)
        self.assertAlmostEqual(self.pulses[0][0],-3/10.5,delta=.001)

    def test_turn_uses_elapsed_motor_time(self):
        self.target['azimuth_deg'] = 90
        def delayed_pulse(x,y):
            self.worker.sdr_pulse_elapsed = .32
            return True
        self.worker._sdr_pulse = delayed_pulse
        self.update()
        self.assertAlmostEqual(self.worker.heading_est,120*.35*.32)

    def test_visual_handoff_accounts_for_motion_once_only(self):
        self.worker._apply_visual_pose(('home',0,0))
        self.worker._apply_visual_pose(('home',.1,-.1))
        self.assertAlmostEqual(self.worker.heading_est,12)
        self.assertAlmostEqual(self.worker.tilt_est,-4)
        self.worker._apply_visual_pose(('home',.1,-.1))
        self.assertAlmostEqual(self.worker.heading_est,12)
        self.worker._apply_visual_pose(('different-home',0,0))
        self.assertIsNone(self.worker.heading_est)
        self.assertIsNone(self.worker.tilt_est)

    def test_unconfirmed_site_blocks_all_sdr_motion(self):
        self.mod.sdr_target.return_value = (None, {'ready':False,'position_warning':'Confirm current location'})
        self.update()
        self.assertEqual(self.pulses,[])
        self.assertIn('Confirm current location',self.worker.snapshot()['message'])

    def test_lost_visual_target_waits_for_motion_telemetry(self):
        self.worker.last_visual_time = time.monotonic()-10
        self.mod.fetch_motion_pose.return_value = None
        self.update()
        self.assertEqual(self.pulses,[])
        self.assertIn('motion status',self.worker.snapshot()['message'])

    def test_fix_expiring_during_motion_status_read_cannot_start_a_turn(self):
        stamp = self.target['position_time']
        with patch.object(self.mod.time, 'time', side_effect=[stamp + 1.9, stamp + 2.1]):
            self.update()
        self.assertEqual(self.pulses, [])
        self.assertIn('fresh drone position', self.worker.snapshot()['message'])

    def test_editing_home_tilt_keeps_north_alignment_and_accumulated_pan(self):
        self.worker.last_cam = (257.8, 0)
        self.worker.heading_est = 20
        self.target.update(azimuth_deg=20, elevation_deg=5)
        self.mod.sdr_target.return_value = (self.target, {'heading':257.8, 'tilt':5})
        self.update()
        self.assertEqual(self.pulses, [])
        self.assertEqual(self.worker.heading_est, 20)

    def test_droneid_coordinate_drives_only_during_visual_loss(self):
        state = droneid_web.State(10, [], 'test')
        state.set_camera({'source':'manual', 'lat':13, 'lon':100, 'heading':0, 'tilt':0,
                          'takeoff_height_m':0.8}, save=False)
        state.ingest([{'Basic ID':{'id':'demo'}}, {'Location/Vector Message':{
            'latitude':13, 'longitude':100.0002, 'height_agl':4}}])
        self.mod.fetch_sdr.side_effect = state.snapshot
        self.mod.sdr_target.side_effect = self.decode_sdr_target
        started = time.monotonic()
        clock = [started]
        self.worker.last_visual_time = started
        with patch.object(self.mod.time, 'monotonic', side_effect=lambda: clock[0]):
            clock[0] = started + 3
            self.update()
            self.mod.fetch_sdr.assert_not_called()
            clock[0] = started + 3.01
            self.update()
            self.assertEqual(self.pulses, [(-1, -1)])
            self.assertEqual(self.worker.snapshot()['sdr_target']['serial'], 'demo')
            self.worker.last_visual_time = clock[0]
            self.update()
            self.assertEqual(self.mod.fetch_sdr.call_count, 1)
            self.assertNotIn('sdr_target', self.worker.snapshot())

    def test_vertical_command_uses_verified_mount_sign(self):
        self.target['azimuth_deg'] = 0
        self.target['elevation_deg'] = 3
        self.update()
        self.assertLess(self.pulses[0][1],0)
        self.assertAlmostEqual(self.worker.tilt_est,3,delta=.01)


class MotorTelemetryTests(unittest.TestCase):
    def test_visual_sighting_ends_an_in_progress_radio_pulse(self):
        mod = load_wired_camera()
        worker = mod.DetectionWorker()
        clock = [100.0]
        commands = []

        def wait(seconds):
            clock[0] += seconds
            if worker.last_visual_time == float('-inf'):
                worker.last_visual_time = clock[0]
            return False

        def ptz(query):
            commands.append((query['c'], clock[0]))
            return True

        with patch.object(mod.time, 'monotonic', side_effect=lambda: clock[0]), patch.object(
                worker.stop_event, 'wait', side_effect=wait), patch.object(mod, 'viewer_ptz', side_effect=ptz):
            worker._sdr_pulse(-1, 0)
        self.assertEqual([command for command, stamp in commands], ['start', 'stop'])
        self.assertLess(commands[1][1] - commands[0][1], mod.SDR_PULSE_SECONDS)

    @unittest.skipIf(drone_photo is None, 'Requires detector environment')
    def test_visual_motion_includes_stop_delay_after_pulse_deadline(self):
        from drone_tracker import Controller
        tracker = drone_photo.DroneTracker(start_controller=False)
        tracker.cfg.rate_u = tracker.cfg.rate_v = -2
        controller = Controller(tracker)
        controller.pulse = (-.2, 0, .20)
        controller.last_integrate = .15
        clock = [.24]
        def stop():
            clock[0] += .04
            return True
        with patch('drone_tracker.time.monotonic',side_effect=lambda:clock[0]), patch.object(
                tracker.ptz,'stop',side_effect=stop):
            controller._stop_pulse(.24)
        # End estimate .26 includes the scheduler delay and half the stop RTT.
        self.assertAlmostEqual(tracker.motion_pan_seconds,.2*(.26-.15))

    @unittest.skipIf(drone_photo is None, 'Requires detector environment')
    def test_motor_integral_survives_image_rezero_and_stop(self):
        tracker = drone_photo.DroneTracker(start_controller=False)
        tracker.cfg.rate_u = tracker.cfg.rate_v = -2
        tracker.integrate_camera(-.2, .3, .2)
        tracker.cam_u = tracker.cam_v = 0
        with patch.object(tracker.ptz,'stop',return_value=True):
            tracker.stop()
        status = tracker.headers()
        self.assertAlmostEqual(float(status['X-Motion-Pan-Seconds']),.04)
        self.assertAlmostEqual(float(status['X-Motion-Tilt-Seconds']),-.06)

    def test_short_sdr_pulse_does_not_wait_for_extra_heartbeat(self):
        mod = load_wired_camera()
        worker = mod.DetectionWorker()
        clock = [0.0]
        commands = []
        def wait(seconds):
            clock[0] += seconds
            return False
        def ptz(query,**kwargs):
            commands.append((query['c'],clock[0]))
            return True
        with patch.object(mod.time,'monotonic',side_effect=lambda:clock[0]), patch.object(
                worker.stop_event,'wait',side_effect=wait), patch.object(mod,'viewer_ptz',side_effect=ptz):
            worker._sdr_pulse(-1,0)
        self.assertEqual([c[0] for c in commands],['start','stop'])
        self.assertAlmostEqual(commands[-1][1],mod.SDR_PULSE_SECONDS)
        self.assertAlmostEqual(worker.sdr_pulse_elapsed,mod.SDR_PULSE_SECONDS)

    def test_unconfirmed_stop_discards_pose(self):
        mod = load_wired_camera()
        worker = mod.DetectionWorker()
        worker.heading_est = 45
        worker.tilt_est = 10
        with patch.object(mod,'SDR_PULSE_SECONDS',0), patch.object(mod,'viewer_ptz',side_effect=[True,False]):
            with self.assertRaisesRegex(ValueError,'stop unconfirmed'):
                worker._sdr_pulse(-1,0)
        self.assertIsNone(worker.heading_est)
        self.assertIsNone(worker.tilt_est)

    def test_calibration_direction_shared_unless_explicit_override(self):
        mod = load_wired_camera()
        calibration = json.dumps({'source':'bidirectional-image-shift','rate_u':-2,'rate_v':-2})
        with patch.dict(mod.os.environ, {}, clear=True), patch.object(mod.Path,'read_text',return_value=calibration):
            self.assertEqual(mod.sdr_axis_signs(),(-1,-1))
            with patch.dict(mod.os.environ,{'SDR_TILT_SIGN':'1'}):
                self.assertEqual(mod.sdr_axis_signs(),(-1,mod.SDR_TILT_SIGN))

    def test_ambiguous_drone_cannot_be_used_for_heading_anchor(self):
        mod = load_wired_camera()
        drone = {'active':True, 'gps_fix':True, 'position_time':time.time(),
                 'relative':{'azimuth_deg':90,'elevation_deg':10}}
        self.assertIsNone(mod.sdr_target({'drones':[drone,drone]})[0])
        self.assertIsNotNone(mod.sdr_target({'drones':[drone]})[0])

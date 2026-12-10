import time
import unittest
from unittest.mock import patch

from test_camera_timing import drone_photo


@unittest.skipIf(drone_photo is None, "Requires detector environment")
class CenteringTests(unittest.TestCase):
    def setUp(self):
        self.tracker = drone_photo.DroneTracker(start_controller=False)
        self.tracker.auto = True
        self.tracker.tilt_verified = True
        self.now = time.monotonic()
        clock = patch("drone_tracker.time.monotonic", side_effect=lambda: self.now)
        clock.start()
        self.addCleanup(clock.stop)

    def measure(self, u, v):
        self.now += 0.18
        # Raw sensor coordinates are rotated 180 degrees for the display.
        x, y = 0.5 - u, 0.5 + v
        self.tracker.update((x-0.02, y-0.02, x+0.02, y+0.02), 1, self.now, True)

    def test_fast_correction_only_on_confirmed_far_axis(self):
        self.tracker.cfg.rate_u = self.tracker.cfg.rate_v = 2.0
        self.measure(.24, -.10)
        self.measure(.35, -.10)
        self.assertGreater(self.tracker.pending_pulse[0], .22)
        self.assertLessEqual(self.tracker.pending_pulse[0], .30)
        self.measure(.36, -.10)
        pan, tilt, duration, _ = self.tracker.pending_pulse
        self.assertAlmostEqual(pan, .30)
        self.assertAlmostEqual(tilt, -.175)
        self.assertEqual(duration, .20)

    def test_speed_changes_correction_at_same_offset_on_both_axes(self):
        self.tracker.cfg.rate_u = self.tracker.cfg.rate_v = 2
        def command(start, interval):
            self.tracker._reset_servo(self.now)
            self.now += self.tracker.cfg.center_settle
            self.measure(start, -start)
            self.now += interval - .18
            self.measure(.13, -.13)
            pan, tilt, _, _ = self.tracker.pending_pulse
            self.assertAlmostEqual(pan, -tilt)
            return pan
        inward = command(.17, .18)
        still = command(.13, .18)
        slow = command(.09, .36)
        fast = command(.09, .18)
        self.assertLess(inward, still)
        self.assertLess(still, slow)
        self.assertLess(slow, fast)

    def test_vertical_departure_releases_hold_and_accelerates_both_directions(self):
        self.tracker.cfg.rate_v = 2
        for direction in (-1, 1):
            self.measure(0, 0)
            self.measure(0, direction * .085)
            self.assertIsNone(self.tracker.pending_pulse)
            self.measure(0, direction * .085)
            self.assertAlmostEqual(self.tracker.pending_pulse[1], direction * .14875 * (.6 if direction > 0 else 1))
            self.measure(0, direction * .18)
            self.measure(0, direction * .18)
            self.assertAlmostEqual(self.tracker.pending_pulse[1], direction * .30 * (.6 if direction > 0 else 1))
            self.measure(0, 0)
            self.assertIsNone(self.tracker.pending_pulse)

    def test_small_descent_releases_hold_and_reversal_keeps_full_down_command(self):
        self.tracker.cfg.rate_v = -2
        self.measure(0, 0)
        self.measure(0, -.065)
        self.assertIsNone(self.tracker.pending_pulse)
        self.measure(0, -.065)
        self.assertGreater(self.tracker.pending_pulse[1], 0)
        self.measure(0, .30)
        self.measure(0, .30)
        self.assertAlmostEqual(self.tracker.pending_pulse[1], -.18)
        self.assertEqual(self.tracker.control_target(self.now)[0], 'pulse')
        self.tracker.pulse_finished(self.now)
        self.now += self.tracker.cfg.center_settle
        self.measure(0, -.10)
        self.measure(0, -.10)
        self.assertAlmostEqual(self.tracker.pending_pulse[1], .175)

    def test_calibrated_diagonal_correction_centers_in_three_moves(self):
        self.tracker.cfg.rate_u = -2.2916667
        self.tracker.cfg.rate_v = -2.962963
        u, v = .20, -.16
        for _ in range(3):
            self.measure(u, v)
            self.measure(u, v)
            mode, command, _ = self.tracker.control_target(self.now)
            self.assertEqual(mode, "pulse")
            pan, tilt, seconds = command
            u -= pan * self.tracker.cfg.rate_u * seconds
            v -= tilt * self.tracker.cfg.rate_v * seconds
            self.assertGreaterEqual(u, 0)
            self.assertLessEqual(v, 0)
            self.now += seconds
            self.tracker.pulse_finished(self.now)
            self.now += self.tracker.cfg.center_settle
        self.measure(u, v)
        self.assertTrue(self.tracker.center_hold)
        self.assertIsNone(self.tracker.pending_pulse)

    def test_stationary_drone_converges_and_stays_centered(self):
        u, v = 0.29, -0.24
        for _ in range(80):
            self.measure(u, v)
            mode, pulse, _ = self.tracker.control_target(self.now)
            if mode == "pulse":
                x, y, dt = pulse
                u -= x * self.tracker.cfg.rate_u * dt
                v -= y * self.tracker.cfg.rate_v * dt
                self.now += dt
                self.tracker.pulse_finished(self.now)
        self.assertLessEqual(abs(u), self.tracker.cfg.center_deadzone_u)
        self.assertLessEqual(abs(v), self.tracker.cfg.center_deadzone_v)
        for jitter in (0.01, -0.02, 0.03):
            self.measure(jitter, -jitter)
            self.assertIsNone(self.tracker.pending_pulse)

    def test_centered_frame_cancels_queued_or_active_motion(self):
        self.measure(.2, 0)
        self.assertIsNone(self.tracker.pending_pulse)
        self.measure(.2, 0)
        self.assertIsNotNone(self.tracker.pending_pulse)
        self.measure(.01, 0)
        self.assertIsNone(self.tracker.pending_pulse)
        self.measure(.2, 0)
        self.measure(.2, 0)
        self.assertEqual(self.tracker.control_target(self.now)[0], "pulse")
        self.measure(0, 0)
        self.assertTrue(self.tracker.cancel_pulse)

    def test_moving_target_preserves_calibration_and_reverses_tilt(self):
        self.measure(0, .20)
        self.measure(0, .20)
        mode, up, _ = self.tracker.control_target(self.now)
        self.assertEqual(mode, "pulse")
        self.tracker.pulse_finished(self.now)
        self.now += self.tracker.cfg.center_settle
        self.measure(0, .25)
        self.measure(0, .26)
        self.assertTrue(self.tracker.tilt_verified)
        self.measure(0, -.20)
        self.measure(0, -.21)
        mode, down, _ = self.tracker.control_target(self.now)
        self.assertEqual(mode, "pulse")
        self.assertLess(up[1] * down[1], 0)

    def test_calibration_tracks_both_motor_polarities_in_raw_jpegs(self):
        from io import BytesIO
        import numpy as np
        from PIL import Image
        texture = np.random.default_rng(4).integers(0, 256, (180, 320), dtype=np.uint8)
        for motor_sign in (-1, 1):
            def jpeg(offset):
                buf = BytesIO()
                # Simulated raw camera rotates the upright scene by 180 degrees.
                Image.fromarray(np.roll(texture, offset, axis=0)[::-1, ::-1]).save(buf, format="JPEG", quality=98)
                return buf.getvalue()
            with patch.object(self.tracker.ptz, "fresh_snap", side_effect=[
                    jpeg(0), jpeg(12 * motor_sign), jpeg(0)]), patch.object(self.tracker, "_pulse"):
                self.tracker.cfg.rate_v = self.tracker._measure_axis(1, .15, .55, .35)
            for error in (-.20, .20):
                self.tracker._reset_servo(self.now)
                self.now += self.tracker.cfg.center_settle
                self.measure(0, error)
                self.measure(0, error)
                _, y, duration, _ = self.tracker.pending_pulse
                # Independent simulated actuator: positive tilt shifts background by 12 pixels
                # down or up in the upright image for a .15-speed, .55-second pulse.
                after = error - motor_sign * (12 / 180) * y * duration / (.15 * .55)
                self.assertLess(abs(after), abs(error))

    def test_confirmed_outward_crossing_releases_before_frame_edge(self):
        for x, y in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            self.measure(0, 0)
            self.measure(.06*x, .06*y)
            self.assertIsNone(self.tracker.pending_pulse)
            self.measure(.12*x, .12*y)
            self.assertIsNotNone(self.tracker.pending_pulse)
            self.assertFalse(self.tracker.center_hold)

    def test_stationary_offset_releases_hold_in_each_direction(self):
        for u, v in ((.035, 0), (-.035, 0), (0, .035), (0, -.035)):
            self.measure(0, 0)
            for _ in range(4):
                self.measure(u, v)
                self.assertIsNone(self.tracker.pending_pulse)
            self.measure(u, v)
            self.assertIsNotNone(self.tracker.pending_pulse)

    def test_hover_box_wobble_does_not_move_camera(self):
        self.measure(0, 0)
        for offset in (.038, -.04, .045, -.035) * 4:
            for _ in range(3):
                self.measure(offset, -offset)
                self.assertTrue(self.tracker.center_hold)
                self.assertIsNone(self.tracker.pending_pulse)

    def test_hold_through_misses_and_jitter_then_resume(self):
        self.measure(.01, -.02)
        self.assertTrue(self.tracker.center_hold)
        for u in (.026, .029, -.08, .12, -.12):
            self.measure(u, .015)
            self.assertTrue(self.tracker.center_hold)
            self.assertIsNone(self.tracker.pending_pulse)
        self.tracker.update(None, 0, self.now, True)
        self.now += 3
        self.measure(.17, .01)
        self.assertTrue(self.tracker.center_hold)
        self.measure(.18, .01)
        self.assertFalse(self.tracker.center_hold)
        self.assertIsNotNone(self.tracker.pending_pulse)

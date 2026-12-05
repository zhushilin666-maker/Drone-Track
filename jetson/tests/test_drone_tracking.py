import unittest

import numpy as np

from drone_tracking import parser, resolve_class
from tracking_core import DroneTracker, Status, pick_detection

A = [0.1, 0.2, 0.2, 0.3, 0.8]
B = [0.7, 0.7, 0.8, 0.8, 0.99]


class TrackingTests(unittest.TestCase):
    def test_initial_auto_acquisition_and_no_fake_coordinates(self):
        tracker = DroneTracker()
        self.assertEqual(tracker.update([], 0).status, Status.SEARCHING)
        self.assertEqual(tracker.update([A, B], 0.03).raw_box, tuple(B[:4]))

    def test_lock_survives_confidence_change(self):
        tracker = DroneTracker()
        first = tracker.update([A], 0)
        track = tracker.update([[0.11, 0.2, 0.21, 0.3, 0.5], B], 0.03)
        self.assertEqual(track.track_id, first.track_id)
        self.assertTrue(track.valid)
        self.assertLess(track.center[0], 0.25)

    def test_miss_invalid_then_automatically_selects_new_target(self):
        tracker = DroneTracker(hold_seconds=0.1)
        first = tracker.update([A], 0)
        held = tracker.update([], 0.03)
        self.assertEqual(held.status, Status.HOLD)
        self.assertFalse(held.valid)
        self.assertEqual(held.box, (0, 0, 0, 0))
        self.assertEqual(held.error, (0, 0))
        selected = tracker.update([B], 0.11)
        self.assertTrue(selected.valid)
        self.assertGreater(selected.track_id, first.track_id)
        self.assertEqual(selected.box, tuple(B[:4]))

    def test_empty_scene_keeps_searching_until_new_detection(self):
        tracker = DroneTracker(hold_seconds=0)
        first = tracker.update([A], 0)
        for timestamp in (0.03, 0.06, 0.09):
            result = tracker.update([], timestamp)
            self.assertEqual(result.status, Status.SEARCHING)
            self.assertFalse(result.valid)
        selected = tracker.update([B], 0.12)
        self.assertTrue(selected.valid)
        self.assertGreater(selected.track_id, first.track_id)

    def test_zero_hold_switches_in_same_frame_and_resets_smoothing(self):
        tracker = DroneTracker(hold_seconds=0, smooth_seconds=0.5)
        first = tracker.update([A], 0)
        selected = tracker.update([B], 0.03)
        self.assertTrue(selected.valid)
        self.assertGreater(selected.track_id, first.track_id)
        self.assertEqual(selected.box, tuple(B[:4]))

    def test_configured_hold_delays_switch_to_other_target(self):
        tracker = DroneTracker(hold_seconds=0.1)
        first = tracker.update([A], 0)
        held = tracker.update([B], 0.03)
        self.assertFalse(held.valid)
        self.assertEqual(held.track_id, first.track_id)
        selected = tracker.update([B], 0.11)
        self.assertTrue(selected.valid)
        self.assertGreater(selected.track_id, first.track_id)

    def test_recovery_within_hold_resets_smoothing_history(self):
        tracker = DroneTracker()
        first = tracker.update([A], 0)
        tracker.update([], 0.03)
        moved = [0.2, 0.2, 0.3, 0.3, 0.8]
        recovered = tracker.update([moved], 0.06)
        self.assertEqual(recovered.track_id, first.track_id)
        self.assertEqual(recovered.box, tuple(moved[:4]))

    def test_zero_hold_searches_on_first_miss(self):
        tracker = DroneTracker(hold_seconds=0)
        tracker.update([A], 0)
        self.assertEqual(tracker.update([], 0.03).status, Status.SEARCHING)

    def test_motion_reversal_has_no_velocity_overshoot(self):
        tracker = DroneTracker(smooth_seconds=0)
        for i, x in enumerate([0.1, 0.2, 0.3, 0.2, 0.1]):
            measured = tracker.update([[x, 0.2, x + 0.1, 0.3, 0.8]], i * 0.03)
            self.assertTrue(measured.valid)
            np.testing.assert_allclose(measured.center, [x + 0.05, 0.25])
        self.assertEqual(tracker.update([], 0.16).box, (0, 0, 0, 0))

    def test_smoothing_depends_on_elapsed_time(self):
        tracker = DroneTracker(smooth_seconds=0.03)
        tracker.update([A], 0)
        moved = [0.2, 0.2, 0.3, 0.3, 0.8]
        smoothed = tracker.update([moved], 0.03)
        self.assertGreater(smoothed.center[0], 0.15)
        self.assertLess(smoothed.center[0], 0.25)
        self.assertAlmostEqual(smoothed.raw_center[0], 0.25)

    def test_ambiguous_crossing_produces_invalid_observation(self):
        tracker = DroneTracker()
        tracker.update([A], 0)
        track = tracker.update([[0.09, 0.2, 0.19, 0.3, 0.8], [0.11, 0.2, 0.21, 0.3, 0.9]], 0.03)
        self.assertEqual(track.status, Status.HOLD)
        self.assertFalse(track.valid)

    def test_scale_and_distance_gate(self):
        tracker = DroneTracker()
        tracker.update([A], 0)
        self.assertEqual(tracker.update([B, [0, 0, 0.5, 0.5, 0.9]], 0.03).status, Status.HOLD)

    def test_manual_selection_while_searching(self):
        tracker = DroneTracker(hold_seconds=0)
        tracker.update([A], 0)
        tracker.update([], 0.03)
        picked = pick_detection([A, B], (0.75, 0.75))
        selected = tracker.select(picked, 0.06)
        self.assertTrue(selected.valid)
        self.assertEqual(selected.raw_box, tuple(B[:4]))
        self.assertIsNone(pick_detection([A, B], (0.5, 0.5)))

    def test_invalid_boxes_and_clipping(self):
        tracker = DroneTracker()
        track = tracker.update([[np.nan, 0, 1, 1, 0.8], [0.8, 0, 0.1, 1, 0.8]], 0)
        self.assertFalse(track.valid)
        track = tracker.update([[-0.1, 0.1, 0.2, 1.2, 0.8]], 0.03)
        self.assertTrue(all(0 <= v <= 1 for v in track.box))

    def test_model_class_and_usb_default(self):
        self.assertEqual(resolve_class({0: "bird", 1: "drone"}, None), 1)
        self.assertEqual(resolve_class({"0": "drone"}, None), 0)
        with self.assertRaises(ValueError):
            resolve_class({0: "orange"}, None)
        self.assertEqual(parser().parse_args([]).source, "0")
        self.assertEqual(parser().parse_args([]).hold_ms, 250)
        self.assertEqual(parser().parse_args([]).confirm_frames, 2)
        self.assertEqual(parser().parse_args([]).backend, "auto")

    def test_ambiguity_cannot_bypass_zero_hold_or_expiry(self):
        for hold in (0, 0.1):
            tracker = DroneTracker(hold_seconds=hold)
            original = tracker.update([A], 0)
            for timestamp in (0.03, 0.06, 0.12, 0.15):
                track = tracker.update([[0.09, 0.2, 0.19, 0.3, 0.8],
                                        [0.11, 0.2, 0.21, 0.3, 0.9]], timestamp)
                self.assertFalse(track.valid)
                self.assertEqual(track.track_id, original.track_id)
                self.assertEqual(tracker.reason, "ambiguous")

    def test_long_gap_requires_new_identity_without_intermediate_miss(self):
        tracker = DroneTracker(confirm_frames=2)
        tracker.update([A], 0)
        first = tracker.update([A], 0.03)
        self.assertTrue(first.valid)
        self.assertFalse(tracker.update([A], 1.0).valid)
        recovered = tracker.update([A], 1.03)
        self.assertTrue(recovered.valid)
        self.assertGreater(recovered.track_id, first.track_id)

    def test_low_score_can_continue_but_cannot_create_identity(self):
        tracker = DroneTracker(acquire_confidence=0.4, track_confidence=0.1)
        low = [*A[:4], 0.15]
        self.assertFalse(tracker.update([low], 0).valid)
        first = tracker.update([A], 0.03)
        continued = tracker.update([low], 0.06)
        self.assertTrue(continued.valid)
        self.assertEqual(continued.track_id, first.track_id)
        self.assertFalse(tracker.update([[*A[:4], 0.05]], 0.09).valid)

    def test_confirmation_resets_when_candidate_disappears(self):
        tracker = DroneTracker(confirm_frames=2)
        self.assertFalse(tracker.update([A], 0).valid)
        tracker.update([], 0.03)
        self.assertFalse(tracker.update([A], 0.06).valid)
        self.assertTrue(tracker.update([A], 0.09).valid)

    def test_tiny_target_cannot_inherit_image_wide_gate(self):
        tracker = DroneTracker()
        tiny = [0.3, 0.5, 0.3 + 10/640, 0.5 + 10/480, 0.8]
        original = tracker.update([tiny], 0)
        other = [tiny[0]+0.1, tiny[1], tiny[2]+0.1, tiny[3], 0.9]
        result = tracker.update([other], 0.025)
        self.assertFalse(result.valid)
        self.assertEqual(result.track_id, original.track_id)

    def test_manual_reacquire_waits_for_explicit_selection(self):
        tracker = DroneTracker(hold_seconds=0.1, auto_reacquire=False)
        first = tracker.update([A], 0)
        tracker.update([], 0.03)
        self.assertEqual(tracker.update([B], 0.12).status, Status.WAITING)
        self.assertEqual(tracker.update([B], 0.15).status, Status.WAITING)
        tracker.reset()
        self.assertGreater(tracker.update([B], 0.18).track_id, first.track_id)


if __name__ == "__main__":
    unittest.main()

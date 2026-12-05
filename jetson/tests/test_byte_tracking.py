import unittest

import numpy as np

from byte_tracking import BoxKalman, ByteTrackDroneTracker, ByteTrackPool
from tracking_core import Status


def detection(cx, cy=0.5, width=0.04, height=0.05, confidence=0.8):
    return [cx-width/2, cy-height/2, cx+width/2, cy+height/2, confidence]


class ByteTrackTests(unittest.TestCase):
    def test_confirmation_then_low_score_continuation(self):
        pool = ByteTrackPool(confirm_frames=2)
        self.assertEqual(pool.update([detection(0.2)], 0), [])
        first = pool.update([detection(0.205)], 0.025)[0]
        identity = first.identity
        continued = pool.update([detection(0.21, confidence=0.15)], 0.05)[0]
        self.assertEqual(continued.identity, identity)
        self.assertEqual(continued.stage, "low")
        pool.update([], 0.075)
        self.assertEqual(pool.update([detection(0.215, confidence=0.15)], 0.1), [])
        self.assertEqual(pool.update([detection(0.22)], 0.125)[0].identity, identity)

    def test_low_score_cannot_start_trajectory(self):
        pool = ByteTrackPool(confirm_frames=1)
        self.assertEqual(pool.update([detection(0.2, confidence=0.15)], 0), [])
        self.assertEqual(pool.tracks, {})

    def test_empty_updates_expire_by_seconds(self):
        pool = ByteTrackPool(confirm_frames=1, buffer_seconds=0.1)
        identity = pool.update([detection(0.2)], 0)[0].identity
        pool.update([], 0.03)
        self.assertIn(identity, pool.tracks)
        pool.update([], 0.101)
        self.assertNotIn(identity, pool.tracks)

    def test_kalman_uses_real_seconds_and_preserves_covariance(self):
        kalman = BoxKalman(np.array(detection(0.2)[:4]))
        kalman.mean[4] = 0.4
        kalman.predict(0.025)
        self.assertAlmostEqual(kalman.mean[0], 0.21)
        kalman.predict(0.075)
        self.assertAlmostEqual(kalman.mean[0], 0.24)
        for i in range(100):
            kalman.predict(0.02)
            kalman.correct(np.array(detection(0.24 + (i+1)*0.008)[:4]), 0.8)
        np.testing.assert_allclose(kalman.covariance, kalman.covariance.T, atol=1e-12)
        self.assertGreaterEqual(np.linalg.eigvalsh(kalman.covariance).min(), -1e-12)
        self.assertAlmostEqual(kalman.mean[4], 0.4, delta=0.03)

    def test_batched_prediction_matches_individual_kalman_steps(self):
        random = np.random.default_rng(42)
        individual, batched = [], []
        intervals = [0, 0.015, 0.03, 0.08, 0.2]
        for dt in intervals:
            expected = BoxKalman(np.array(detection(0.3)[:4]))
            expected.mean[4:] = random.normal(0, 0.1, 4)
            matrix = random.normal(0, 0.1, (8, 8))
            expected.covariance = matrix @ matrix.T + np.eye(8)*0.001
            actual = BoxKalman(np.array(detection(0.3)[:4]))
            actual.mean = expected.mean.copy()
            actual.covariance = expected.covariance.copy()
            expected.predict(dt)
            individual.append(expected)
            batched.append(actual)
        BoxKalman.predict_batch(batched, intervals)
        for expected, actual in zip(individual, batched):
            np.testing.assert_allclose(actual.mean, expected.mean, atol=1e-12)
            np.testing.assert_allclose(actual.covariance, expected.covariance, atol=1e-12)

    def test_variable_intervals_keep_motion_identity(self):
        pool = ByteTrackPool(confirm_frames=1, ambiguity=0)
        identities = []
        for timestamp in [0, 0.015, 0.04, 0.07, 0.12, 0.16, 0.22]:
            visible = pool.update([detection(0.2 + 0.4*timestamp)], timestamp)
            self.assertEqual(len(visible), 1)
            identities.append(visible[0].identity)
        self.assertEqual(len(set(identities)), 1)

    def test_global_assignment_is_one_to_one(self):
        pool = ByteTrackPool(confirm_frames=1, ambiguity=0)
        pool.update([detection(0.3), detection(0.36)], 0)
        visible = pool.update([detection(0.34), detection(0.305)], 0.03)
        by_id = {track.identity: track for track in visible}
        self.assertEqual(set(by_id), {1, 2})
        self.assertAlmostEqual(by_id[1].raw_box[0], detection(0.305)[0])
        self.assertAlmostEqual(by_id[2].raw_box[0], detection(0.34)[0])

    def test_miss_is_not_returned_as_valid_prediction(self):
        tracker = ByteTrackDroneTracker(confirm_frames=1)
        first = tracker.update([detection(0.2)], 0)
        missed = tracker.update([], 0.03)
        self.assertEqual(missed.status, Status.HOLD)
        self.assertFalse(missed.valid)
        self.assertEqual(missed.raw_box, (0, 0, 0, 0))
        recovered = tracker.update([detection(0.21)], 0.06)
        self.assertEqual(recovered.track_id, first.track_id)
        np.testing.assert_allclose(recovered.raw_center, (0.21, 0.5))

    def test_camera_gap_requires_confirmation_and_new_lock(self):
        tracker = ByteTrackDroneTracker(confirm_frames=2)
        tracker.update([detection(0.2)], 0)
        first = tracker.update([detection(0.2)], 0.03)
        old_identity = tracker.selected_id
        self.assertFalse(tracker.update([detection(0.2)], 1).valid)
        recovered = tracker.update([detection(0.2)], 1.03)
        self.assertTrue(recovered.valid)
        self.assertGreater(recovered.track_id, first.track_id)
        self.assertNotEqual(tracker.selected_id, old_identity)

    def test_manual_selection_and_manual_loss_policy(self):
        tracker = ByteTrackDroneTracker(confirm_frames=1, hold_seconds=0.1, auto_reacquire=False)
        first = tracker.update([detection(0.2)], 0)
        tracker.select(detection(0.8), 0)
        selected = tracker.update([detection(0.2), detection(0.8, confidence=0.15)], 0.03)
        self.assertGreater(selected.track_id, first.track_id)
        self.assertAlmostEqual(selected.raw_center[0], 0.8)
        tracker.update([detection(0.2)], 0.06)
        self.assertEqual(tracker.update([detection(0.2)], 0.15).status, Status.WAITING)
        self.assertEqual(tracker.update([detection(0.2)], 0.18).status, Status.WAITING)
        tracker.reset()
        self.assertTrue(tracker.update([detection(0.2)], 0.21).valid)

    def test_click_on_older_preview_does_not_create_duplicate_trajectory(self):
        tracker = ByteTrackDroneTracker(confirm_frames=1)
        tracker.update([detection(0.2)], 0)
        identity = tracker.selected_id
        tracker.update([detection(0.24)], 0.05)
        tracker.update([detection(0.28)], 0.1)
        tracker.select(detection(0.2), 0)  # click the older displayed frame
        self.assertEqual(tracker.selected_id, identity)
        self.assertEqual(len(tracker.pool.tracks), 1)
        fresh = tracker.update([detection(0.32)], 0.15)
        self.assertTrue(fresh.valid)
        self.assertAlmostEqual(fresh.raw_center[0], 0.32)

    def test_ambiguity_cannot_trigger_highest_score_switch(self):
        tracker = ByteTrackDroneTracker(confirm_frames=1, hold_seconds=0)
        first = tracker.update([detection(0.3)], 0)
        for timestamp in [0.03, 0.06, 0.09]:
            track = tracker.update([detection(0.295), detection(0.305, confidence=0.99)], timestamp)
            self.assertEqual(track.status, Status.HOLD)
            self.assertEqual(track.track_id, first.track_id)
            self.assertEqual(tracker.reason, "bytetrack_ambiguous")
            self.assertEqual(len(tracker.pool.tracks), 1)

    def test_small_target_does_not_absorb_far_detection(self):
        tracker = ByteTrackDroneTracker(confirm_frames=1)
        first = tracker.update([detection(0.3, width=10/640, height=10/480)], 0)
        other = tracker.update([detection(0.4, width=10/640, height=10/480)], 0.025)
        self.assertFalse(other.valid)
        self.assertEqual(other.track_id, first.track_id)

    def test_crossing_with_short_miss_retains_selected_target(self):
        tracker = ByteTrackDroneTracker(confirm_frames=1)
        first_id = None
        valid_after_crossing = False
        for frame in range(61):
            timestamp = frame * 0.04
            a, b = 0.2 + frame*0.01, 0.8 - frame*0.01
            rows = [detection(b, confidence=0.8 if frame == 0 else 0.99)]
            if frame not in {20, 21, 22}:
                rows.append(detection(a, confidence=0.95 if frame == 0 else 0.7))
            if frame == 30:  # overlapping targets can produce only one NMS box
                rows = rows[:1]
            track = tracker.update(rows, timestamp)
            if frame == 0:
                first_id = track.track_id
            if track.valid and abs(a-b) > 0.001:
                self.assertAlmostEqual(track.raw_center[0], a, places=5)
                self.assertEqual(track.track_id, first_id)
                valid_after_crossing |= frame > 35
        self.assertTrue(valid_after_crossing)

    def test_nonfinite_and_backward_timestamps_rejected(self):
        pool = ByteTrackPool()
        pool.update([], 1)
        for timestamp in [float("nan"), float("inf"), 0.5]:
            with self.assertRaises(ValueError):
                pool.update([], timestamp)

    def test_strong_overlap_can_follow_motion_reversal(self):
        tracker = ByteTrackDroneTracker(confirm_frames=2)
        observations = []
        for frame in range(70):
            cx = 0.2 + min(frame, 70-frame)*0.008
            cy = 0.5 + 0.02*np.sin(frame/10)
            observations.append(tracker.update([detection(cx, cy, confidence=0.95)], frame*0.03))
        self.assertEqual(sum(track.valid for track in observations), 69)
        self.assertEqual(len({track.track_id for track in observations if track.valid}), 1)


if __name__ == "__main__":
    unittest.main()

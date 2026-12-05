"""ByteTrack-style two-stage association adapted to timestamped drone detections.

The pool uses constant-velocity XYWH Kalman states, high-score association,
low-score continuation, tentative-track confirmation and Hungarian assignment.
Unlike a frame-count-based tracker, prediction and expiry use elapsed seconds.
Small-object center/covariance gates, ambiguity rejection and optional IMU
Homography GMC are project-specific extensions.
Reference: https://arxiv.org/abs/2110.06864
"""

from dataclasses import dataclass
import math

import numpy as np
from scipy.linalg import cho_factor, cho_solve
from scipy.optimize import linear_sum_assignment

from tracking_core import DroneTracker, Status, Track, clean_detections


def xywh(box):
    size = box[2:4] - box[:2]
    return np.r_[(box[:2] + box[2:4]) / 2, size]


def xyxy(state):
    size = np.maximum(state[2:4], 1e-5)
    return np.r_[state[:2] - size / 2, state[:2] + size / 2]


def measurement_noise(size, confidence=1.0):
    size = np.maximum(size, 1e-5)
    std = np.maximum(np.r_[size * 0.08, size * 0.15], [0.0015, 0.0015, 0.002, 0.002])
    return np.diag((std * max(0.5, 2 * (1 - confidence))) ** 2)


class BoxKalman:
    """Normalized [cx, cy, width, height, vx, vy, vw, vh]; velocities per second."""

    def __init__(self, box):
        self.mean = np.r_[xywh(box), np.zeros(4)]
        noise = measurement_noise(self.mean[2:4])
        self.covariance = np.diag(np.r_[np.diag(noise) * 4, [1.0, 1.0, 0.25, 0.25]])

    def predict(self, dt):
        if dt <= 0:
            return
        motion = np.eye(8)
        motion[:4, 4:] = np.eye(4) * dt
        acceleration = np.diag([9.0, 9.0, 1.0, 1.0])
        gain = np.vstack((np.eye(4) * dt * dt / 2, np.eye(4) * dt))
        process = gain @ acceleration @ gain.T + np.eye(8) * (1e-8 * dt)
        self.mean = motion @ self.mean
        self.mean[2:4] = np.maximum(self.mean[2:4], 1e-5)
        self.covariance = motion @ self.covariance @ motion.T + process

    def correct(self, box, confidence):
        observed = xywh(box)
        noise = measurement_noise(observed[2:4], confidence)
        innovation = self.covariance[:4, :4] + noise
        gain = cho_solve(cho_factor(innovation, lower=True, check_finite=False),
                         self.covariance[:4, :], check_finite=False).T
        self.mean += gain @ (observed - self.mean[:4])
        self.mean[2:4] = np.maximum(self.mean[2:4], 1e-5)
        residual = np.eye(8)
        residual[:, :4] -= gain
        # Joseph form preserves covariance symmetry/positive semidefiniteness.
        self.covariance = residual @ self.covariance @ residual.T + gain @ noise @ gain.T
        self.covariance = (self.covariance + self.covariance.T) / 2

    @staticmethod
    def predict_batch(kalmans, intervals):
        if not kalmans:
            return
        dt = np.maximum(np.asarray(intervals, dtype=float), 0)
        means = np.stack([kalman.mean for kalman in kalmans])
        covariance = np.stack([kalman.covariance for kalman in kalmans])
        means[:, :4] += dt[:, None] * means[:, 4:]
        means[:, 2:4] = np.maximum(means[:, 2:4], 1e-5)
        result = covariance.copy()
        d = dt[:, None, None]
        result[:, :4, :4] += d*(covariance[:, :4, 4:] + covariance[:, 4:, :4]) + d*d*covariance[:, 4:, 4:]
        result[:, :4, 4:] += d*covariance[:, 4:, 4:]
        result[:, 4:, :4] += d*covariance[:, 4:, 4:]
        acceleration = np.array([9.0, 9.0, 1.0, 1.0])
        indices = np.arange(4)
        result[:, indices, indices] += dt[:, None]**4 * acceleration / 4 + dt[:, None]*1e-8
        result[:, indices, indices+4] += dt[:, None]**3 * acceleration / 2
        result[:, indices+4, indices] += dt[:, None]**3 * acceleration / 2
        result[:, indices+4, indices+4] += dt[:, None]**2 * acceleration + dt[:, None]*1e-8
        for index, kalman in enumerate(kalmans):
            kalman.mean, kalman.covariance = means[index], result[index]


@dataclass
class Trajectory:
    identity: int
    kalman: BoxKalman
    raw_box: np.ndarray
    confidence: float
    last_seen: float
    predicted_at: float
    hits: int = 1
    confirmed: bool = False
    observed: bool = True
    lost: bool = False
    stage: str = "new"

    def observe(self, row, timestamp, confirm_frames, stage):
        self.kalman.correct(row[:4], float(row[4]))
        self.raw_box = row[:4].copy()
        self.confidence = float(row[4])
        self.last_seen = timestamp
        self.hits += 1
        self.confirmed = self.confirmed or self.hits >= confirm_frames
        self.observed, self.lost = True, False
        self.stage = stage


class ByteTrackPool:
    def __init__(self, high=0.25, low=0.1, confirm_frames=2, buffer_seconds=1.0,
                 gate=0.18, scale_gate=2.5, ambiguity=0.015):
        if (not all(math.isfinite(v) for v in (high, low, buffer_seconds, gate, scale_gate, ambiguity))
                or not 0 < low <= high <= 1 or confirm_frames < 1 or buffer_seconds <= 0
                or not 0 < gate <= 2 or scale_gate < 0 or ambiguity < 0):
            raise ValueError("Invalid ByteTrack parameters")
        self.high, self.low = high, low
        self.confirm_frames, self.buffer_seconds = confirm_frames, buffer_seconds
        self.gate, self.scale_gate, self.ambiguity = gate, scale_gate, ambiguity
        self.next_identity = 1
        self.clear()

    def clear(self):
        self.tracks = {}
        self.last_timestamp = None
        self.ambiguous_ids = set()

    def _create(self, row, timestamp, forced=False):
        identity = self.next_identity
        self.next_identity += 1
        track = Trajectory(identity, BoxKalman(row[:4]), row[:4].copy(), float(row[4]),
                           timestamp, timestamp, confirmed=forced or self.confirm_frames == 1)
        self.tracks[identity] = track
        return track

    def select_detection(self, row, timestamp):
        """Map an explicit click to its trajectory; manual selection may create a track."""
        candidates = []
        for track in self.tracks.values():
            historical = track.kalman.mean.copy()
            historical[:4] += historical[4:] * (timestamp-track.predicted_at)
            overlap = max(DroneTracker._iou(track.raw_box, row[:4]),
                          DroneTracker._iou(xyxy(historical), row[:4]))
            candidates.append((overlap, track))
        if candidates:
            overlap, selected = max(candidates, key=lambda item: item[0])
            if overlap >= 0.5:
                selected.confirmed = True
                return selected
        return self._create(row, timestamp, forced=True)

    @staticmethod
    def _apply_homography(trajectories, homography, frame_size):
        """Shift predicted normalized centers by camera rotation homography H (pixel coords)."""
        if not trajectories or homography is None or frame_size is None:
            return
        width, height = float(frame_size[0]), float(frame_size[1])
        H = np.asarray(homography, dtype=np.float64)
        centers = np.array([[t.kalman.mean[0] * width, t.kalman.mean[1] * height, 1.0]
                            for t in trajectories], dtype=np.float64)
        warped = centers @ H.T
        w = warped[:, 2]
        valid = np.abs(w) > 1e-6
        for idx, track in enumerate(trajectories):
            if valid[idx]:
                track.kalman.mean[0] = float(np.clip(warped[idx, 0] / w[idx] / width, -0.5, 1.5))
                track.kalman.mean[1] = float(np.clip(warped[idx, 1] / w[idx] / height, -0.5, 1.5))

    def _costs(self, tracks, rows, timestamp):
        cost = np.full((len(tracks), len(rows)), np.inf)
        ambiguity_score = cost.copy()
        if not len(tracks) or not len(rows):
            return cost, ambiguity_score
        means = np.stack([track.kalman.mean for track in tracks])
        covariance = np.stack([track.kalman.covariance[:2, :2] for track in tracks])
        raw = np.stack([track.raw_box for track in tracks])
        sizes = np.maximum(means[:, 2:4], 1e-5)
        predicted = np.column_stack((means[:, :2]-sizes/2, means[:, :2]+sizes/2))
        centers = (rows[:, :2] + rows[:, 2:4]) / 2
        areas = np.prod(rows[:, 2:4] - rows[:, :2], axis=1)
        delta = centers[None, :, :] - means[:, None, :2]
        distance = np.linalg.norm(delta, axis=2)
        elapsed = np.maximum(0, timestamp - np.array([track.last_seen for track in tracks]))
        if self.scale_gate:
            diagonal = np.linalg.norm(raw[:, 2:4]-raw[:, :2], axis=1)
            gates = np.minimum(self.gate, np.maximum(0.015, self.scale_gate*diagonal) + 0.5*elapsed)
        else:
            gates = np.full(len(tracks), self.gate)
        gate = gates[:, None]
        ratio = areas[None, :] / np.maximum(np.prod(raw[:, 2:4]-raw[:, :2], axis=1)[:, None], 1e-9)
        noise = (np.maximum(sizes*0.08, 0.0015)*0.5)**2
        a, b, d = covariance[:, 0, 0] + noise[:, 0], covariance[:, 0, 1], covariance[:, 1, 1] + noise[:, 1]
        determinant = np.maximum(a*d-b*b, 1e-18)[:, None]
        mahalanobis = (d[:, None]*delta[:, :, 0]**2 + a[:, None]*delta[:, :, 1]**2
                       - 2*b[:, None]*delta[:, :, 0]*delta[:, :, 1]) / determinant
        intersection = np.prod(np.maximum(0, np.minimum(predicted[:, None, 2:4], rows[None, :, 2:4])
                                           - np.maximum(predicted[:, None, :2], rows[None, :, :2])), axis=2)
        union = np.prod(sizes, axis=1)[:, None] + areas[None, :] - intersection
        overlaps = intersection / np.maximum(union, 1e-9)
        plausible_motion = (mahalanobis <= 16) | ((overlaps >= 0.25) & (distance <= gate/2))
        valid = (distance <= gate) & (ratio >= 0.25) & (ratio <= 4) & plausible_motion
        cost = 0.6*(1-overlaps) + 0.4*distance/gate + 0.1*(1-rows[None, :, 4])
        return np.where(valid, cost, np.inf), np.where(valid, distance + 0.05*(1-overlaps), np.inf)

    def _match(self, tracks, rows, timestamp):
        cost, scores = self._costs(tracks, rows, timestamp)
        blocked_rows, blocked_columns = set(), set()
        if self.ambiguity > 0:
            for index, values in enumerate(scores):
                order = np.argsort(values)
                if len(order) > 1 and np.isfinite(values[order[1]]) and values[order[1]] - values[order[0]] < self.ambiguity:
                    blocked_rows.add(index)
                    blocked_columns.update(map(int, order[:2]))
            for index, values in enumerate(scores.T):
                order = np.argsort(values)
                if len(order) > 1 and np.isfinite(values[order[1]]) and values[order[1]] - values[order[0]] < self.ambiguity:
                    blocked_columns.add(index)
                    blocked_rows.update(map(int, order[:2]))
        self.ambiguous_ids.update(tracks[index].identity for index in blocked_rows)
        for index in blocked_rows:
            cost[index, :] = np.inf
        for index in blocked_columns:
            cost[:, index] = np.inf
        if not len(tracks) or not len(rows):
            return [], set(range(len(rows))), blocked_columns
        threshold = 0.85
        augmented = np.full((len(tracks), len(rows) + len(tracks)), threshold + 1e-6)
        augmented[:, :len(rows)] = np.where(np.isfinite(cost), cost, 1e6)
        row_ids, column_ids = linear_sum_assignment(augmented)
        matches = [(int(a), int(b)) for a, b in zip(row_ids, column_ids)
                   if b < len(rows) and cost[a, b] <= threshold]
        return matches, set(range(len(rows))) - {b for _, b in matches}, blocked_columns

    def update(self, detections, timestamp, homography=None, frame_size=None):
        if not math.isfinite(timestamp) or (self.last_timestamp is not None and timestamp < self.last_timestamp):
            raise ValueError("ByteTrack timestamp must be finite and monotonic")
        rows = clean_detections(detections)
        self.last_timestamp = timestamp
        self.ambiguous_ids = set()
        self.tracks = {identity: track for identity, track in self.tracks.items()
                       if timestamp - track.last_seen <= self.buffer_seconds}
        previously_active = {identity for identity, track in self.tracks.items() if not track.lost}
        trajectories = list(self.tracks.values())
        BoxKalman.predict_batch([track.kalman for track in trajectories],
                                 [timestamp-track.predicted_at for track in trajectories])
        # Apply IMU-derived camera motion compensation before association.
        self._apply_homography(trajectories, homography, frame_size)
        for track in trajectories:
            track.predicted_at, track.observed = timestamp, False
        high = rows[rows[:, 4] >= self.high]
        low = rows[(rows[:, 4] >= self.low) & (rows[:, 4] < self.high)]
        confirmed = [track for track in self.tracks.values() if track.confirmed]
        matches, remaining_high, blocked_high = self._match(confirmed, high, timestamp)
        matched_ids = set()
        for a, b in matches:
            confirmed[a].observe(high[b], timestamp, self.confirm_frames, "high")
            matched_ids.add(confirmed[a].identity)
        continuation = [track for track in confirmed
                        if track.identity not in matched_ids and track.identity in previously_active
                        and track.identity not in self.ambiguous_ids]
        matches, _, _ = self._match(continuation, low, timestamp)
        for a, b in matches:
            continuation[a].observe(low[b], timestamp, self.confirm_frames, "low")
        remaining_indices = sorted(remaining_high - blocked_high)
        tentative = [track for track in self.tracks.values() if not track.confirmed]
        candidates = high[remaining_indices]
        matches, remaining, blocked = self._match(tentative, candidates, timestamp)
        for a, b in matches:
            tentative[a].observe(candidates[b], timestamp, self.confirm_frames, "confirm")
        for track in list(self.tracks.values()):
            if not track.observed:
                if not track.confirmed:
                    del self.tracks[track.identity]
                else:
                    track.lost, track.hits = True, 0
        for index in sorted(remaining - blocked):
            self._create(candidates[index], timestamp)
        return [track for track in self.tracks.values() if track.confirmed and track.observed]


class ByteTrackDroneTracker(DroneTracker):
    """Multi-target trajectory pool plus one explicitly selected control target."""

    def __init__(self, *args, buffer_seconds=1.0, **kwargs):
        self.pool = None
        super().__init__(*args, **kwargs)
        if not math.isfinite(buffer_seconds) or buffer_seconds <= 0:
            raise ValueError("ByteTrack buffer must be positive and finite")
        self.pool = ByteTrackPool(self.acquire_confidence, self.track_confidence, self.confirm_frames,
                                  max(buffer_seconds, self.hold_seconds), self.gate, self.scale_gate, self.ambiguity)

    def reset(self):
        super().reset()
        self.selected_id = None
        if self.pool is not None:
            self.pool.clear()

    def select(self, detection, timestamp):
        rows = clean_detections([detection])
        if not len(rows) or not math.isfinite(timestamp):
            raise ValueError("Invalid selected detection or timestamp")
        trajectory = self.pool.select_detection(rows[0], timestamp)
        result = super().select(rows[0], timestamp)
        self.selected_id = trajectory.identity
        self.reason = "bytetrack_selected"
        return result

    def _acquire_visible(self, visible, timestamp):
        eligible = [track for track in visible if track.confidence >= self.acquire_confidence]
        if not self.armed:
            self.reason = "manual_reselect_required"
            return Track(Status.WAITING, track_id=self.track_id)
        if not eligible:
            self.reason = "bytetrack_confirming" if any(t.observed for t in self.pool.tracks.values()) else "bytetrack_searching"
            return Track(Status.SEARCHING, track_id=self.track_id)
        selected = max(eligible, key=lambda track: track.confidence)
        row = np.r_[selected.raw_box, selected.confidence]
        result = super().select(row, timestamp)
        self.selected_id = selected.identity
        self.reason = "bytetrack_acquired"
        return result

    def update(self, detections, timestamp, homography=None, frame_size=None):
        if not math.isfinite(timestamp) or (self.pool.last_timestamp is not None and timestamp < self.pool.last_timestamp):
            raise ValueError("ByteTrack timestamp must be finite and monotonic")
        gap = timestamp - self.pool.last_timestamp if self.pool.last_timestamp is not None else 0
        if gap > max(0.25, self.hold_seconds):
            had_target = self.selected_id is not None
            self.reset()
            if had_target and not self.auto_reacquire:
                self.armed = False
        visible = self.pool.update(detections, timestamp, homography=homography, frame_size=frame_size)
        self.last_update = timestamp
        if self.selected_id is None:
            return self._acquire_visible(visible, timestamp)
        selected = self.pool.tracks.get(self.selected_id)
        elapsed = max(0.0, timestamp - self.last_seen)
        if self.selected_id in self.pool.ambiguous_ids:
            self.missing = True
            self.reason = "bytetrack_ambiguous"
            return Track(Status.HOLD, track_id=self.track_id)
        if selected is not None and selected.observed and not (self.missing and elapsed > self.hold_seconds):
            alpha = 1.0 if self.missing or self.smooth_seconds == 0 else -math.expm1(-elapsed / self.smooth_seconds)
            self.filtered += alpha * (selected.raw_box - self.filtered)
            self.last_box = selected.raw_box.copy()
            self.last_seen, self.missing = timestamp, False
            self.reason = "bytetrack_matched_" + selected.stage
            return self._observation(np.r_[selected.raw_box, selected.confidence])
        self.missing = True
        if elapsed <= self.hold_seconds and self.hold_seconds > 0:
            self.reason = "bytetrack_missing"
            return Track(Status.HOLD, track_id=self.track_id)
        self.selected_id = None
        self.last_box = self.filtered = self.last_seen = None
        self.armed = self.auto_reacquire
        return self._acquire_visible(visible, timestamp)

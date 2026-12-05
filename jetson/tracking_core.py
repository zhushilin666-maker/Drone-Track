"""Moving-camera tracking: association and smoothing, without velocity extrapolation."""

from dataclasses import dataclass
from enum import IntEnum
import math

import numpy as np


class Status(IntEnum):
    SEARCHING = 0
    TRACKING = 1
    HOLD = 2
    WAITING = 3
    STOPPED = 4
    STALE = 5


ZERO_BOX = (0.0, 0.0, 0.0, 0.0)


def clean_detections(detections):
    rows = np.asarray(detections, dtype=float).reshape(-1, 5)
    rows = rows[np.isfinite(rows).all(axis=1)].copy()
    rows[:, :4] = np.clip(rows[:, :4], 0, 1)
    valid = (rows[:, 2:4] > rows[:, :2]).all(axis=1)
    valid &= (rows[:, 4] >= 0) & (rows[:, 4] <= 1)
    return rows[valid]


@dataclass
class Track:
    status: Status = Status.SEARCHING
    box: tuple = ZERO_BOX
    raw_box: tuple = ZERO_BOX
    confidence: float = 0.0
    track_id: int = 0

    @property
    def valid(self):
        return self.status == Status.TRACKING

    @property
    def center(self):
        x1, y1, x2, y2 = self.box
        return (x1 + x2) / 2, (y1 + y2) / 2

    @property
    def raw_center(self):
        x1, y1, x2, y2 = self.raw_box
        return (x1 + x2) / 2, (y1 + y2) / 2

    @property
    def error(self):
        return tuple(2 * v - 1 for v in self.center) if self.valid else (0.0, 0.0)


class DroneTracker:
    """One target; automatic acquisition and reacquisition after loss.

    timestamp is monotonic seconds (file playback uses frame-index/source-FPS).
    No unmeasured position is returned as a valid control observation.
    """

    def __init__(self, hold_seconds=0.25, gate=0.18, smooth_seconds=0.015, ambiguity=0.015,
                 acquire_confidence=0.25, track_confidence=0.1, confirm_frames=1,
                 scale_gate=2.5, auto_reacquire=True):
        values = (hold_seconds, gate, smooth_seconds, ambiguity, acquire_confidence,
                  track_confidence, scale_gate)
        if (not all(math.isfinite(v) for v in values) or hold_seconds < 0 or not 0 < gate <= 2
                or smooth_seconds < 0 or ambiguity < 0 or scale_gate < 0
                or not 0 < track_confidence <= acquire_confidence <= 1 or confirm_frames < 1):
            raise ValueError("Invalid tracking parameters")
        self.hold_seconds = hold_seconds
        self.gate = gate
        self.smooth_seconds = smooth_seconds
        self.ambiguity = ambiguity
        self.acquire_confidence = acquire_confidence
        self.track_confidence = track_confidence
        self.confirm_frames = confirm_frames
        self.scale_gate = scale_gate
        self.auto_reacquire = auto_reacquire
        self.track_id = 0
        self.reset()

    def reset(self):
        """Explicitly permit automatic acquisition again (r key)."""
        self.armed = True
        self.last_box = self.filtered = None
        self.last_seen = None
        self.last_update = None
        self.missing = False
        self.pending_box = None
        self.pending_count = 0
        self.reason = "searching"

    def select(self, detection, timestamp):
        """Acquire an explicit detection, including while searching after loss."""
        rows = clean_detections([detection])
        if not len(rows):
            raise ValueError("Invalid selected detection")
        chosen = rows[0]
        self.track_id += 1
        self.armed = False
        self.last_box = chosen[:4].copy()
        self.filtered = self.last_box.copy()
        self.last_seen = timestamp
        self.last_update = timestamp
        self.missing = False
        self.pending_box = None
        self.pending_count = 0
        self.reason = "acquired"
        return self._observation(chosen)

    def _observation(self, chosen):
        return Track(Status.TRACKING, tuple(self.filtered), tuple(chosen[:4]),
                     float(chosen[4]), self.track_id)

    def _reacquire(self, rows, timestamp):
        self.reset()
        self.last_update = timestamp
        if not self.auto_reacquire:
            self.armed = False
            self.reason = "manual_reselect_required"
            return Track(Status.WAITING, track_id=self.track_id)
        return self._acquire(rows, timestamp)

    def _distance_gate(self, box, elapsed):
        if self.scale_gate == 0:
            return self.gate
        # A small box must not inherit the full image-wide gate. Allow some extra
        # displacement as the actual sample interval grows, capped by --gate.
        diagonal = np.linalg.norm(box[2:4] - box[:2])
        return min(self.gate, max(0.015, self.scale_gate * diagonal) + 0.5 * elapsed)

    def _acquire(self, rows, timestamp):
        if not self.armed:
            return Track(Status.WAITING, track_id=self.track_id)
        rows = rows[rows[:, 4] >= self.acquire_confidence]
        if not len(rows):
            self.pending_box = None
            self.pending_count = 0
            self.reason = "no_acquisition_detection"
            return Track(Status.SEARCHING, track_id=self.track_id)
        chosen = rows[np.argmax(rows[:, 4])]
        if self.pending_box is not None:
            center = (self.pending_box[:2] + self.pending_box[2:]) / 2
            distances = np.linalg.norm((rows[:, :2] + rows[:, 2:4]) / 2 - center, axis=1)
            ratios = np.prod(rows[:, 2:4] - rows[:, :2], axis=1) / max(
                np.prod(self.pending_box[2:] - self.pending_box[:2]), 1e-9)
            matches = np.flatnonzero((distances <= self._distance_gate(self.pending_box, 0))
                                     & (ratios >= 0.25) & (ratios <= 4))
            if len(matches):
                chosen = rows[matches[np.argmin(distances[matches])]]
                self.pending_count += 1
            else:
                self.pending_count = 1
        else:
            self.pending_count = 1
        self.pending_box = chosen[:4].copy()
        if self.pending_count >= self.confirm_frames:
            return self.select(chosen, timestamp)
        self.reason = "confirming"
        return Track(Status.SEARCHING, track_id=self.track_id)

    @staticmethod
    def _iou(a, b):
        intersection = np.prod(np.maximum(0, np.minimum(a[2:4], b[2:4]) - np.maximum(a[:2], b[:2])))
        union = np.prod(a[2:4] - a[:2]) + np.prod(b[2:4] - b[:2]) - intersection
        return intersection / max(union, 1e-9)

    def update(self, detections, timestamp):
        if not math.isfinite(timestamp):
            raise ValueError("timestamp must be finite")
        rows = clean_detections(detections)
        rows = rows[rows[:, 4] >= self.track_confidence]
        gap = max(0.0, timestamp - self.last_update) if self.last_update is not None else 0
        self.last_update = timestamp
        if gap > max(0.25, self.hold_seconds):
            # A fresh image after a camera stall cannot silently continue an old ID.
            if self.last_box is not None:
                return self._reacquire(rows, timestamp)
            self.pending_box = None
            self.pending_count = 0
        if self.last_box is None:
            return self._acquire(rows, timestamp)
        elapsed = max(0.0, timestamp - self.last_seen)
        center = (self.last_box[:2] + self.last_box[2:4]) / 2
        area = np.prod(self.last_box[2:4] - self.last_box[:2])
        gate = self._distance_gate(self.last_box, elapsed)
        candidates = []
        for row in rows:
            distance = np.linalg.norm((row[:2] + row[2:4]) / 2 - center)
            ratio = np.prod(row[2:4] - row[:2]) / max(area, 1e-9)
            overlap = self._iou(self.last_box, row[:4])
            if distance <= gate and 0.25 <= ratio <= 4:
                candidates.append((distance + 0.05 * (1 - overlap), row))
        candidates.sort(key=lambda pair: pair[0])
        ambiguous = len(candidates) > 1 and candidates[1][0] - candidates[0][0] < self.ambiguity
        if ambiguous:
            # Do not turn an ambiguous association into an immediate highest-score
            # acquisition, including with --hold-ms 0 or after repeated ambiguity.
            self.missing = True
            self.reason = "ambiguous"
            return Track(Status.HOLD, track_id=self.track_id)
        if self.missing and elapsed > self.hold_seconds:
            return self._reacquire(rows, timestamp)
        if candidates:
            chosen = candidates[0][1]
            # Resume directly from a fresh observation after a miss: don't pull toward stale history.
            alpha = 1.0 if self.missing or self.smooth_seconds == 0 else -math.expm1(-elapsed / self.smooth_seconds)
            self.filtered += alpha * (chosen[:4] - self.filtered)
            self.last_box = chosen[:4].copy()
            self.last_seen = timestamp
            self.missing = False
            self.reason = "matched"
            return self._observation(chosen)
        self.missing = True
        self.reason = "no_association"
        if elapsed > self.hold_seconds or self.hold_seconds == 0:
            return self._reacquire(rows, timestamp)
        return Track(Status.HOLD, track_id=self.track_id)


def pick_detection(detections, point):
    """Pick the smallest displayed box containing the normalized mouse position."""
    x, y = point
    rows = clean_detections(detections)
    hits = [row for row in rows if row[0] <= x <= row[2] and row[1] <= y <= row[3]]
    return min(hits, key=lambda row: (row[2] - row[0]) * (row[3] - row[1])).copy() if hits else None

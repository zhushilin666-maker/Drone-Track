"""Streaming log analysis, with bounded memory for live summaries."""

from collections import Counter, deque
import math

import numpy as np


TIMINGS = ("capture_wait_ms", "inference_ms", "preprocess_ms", "network_ms", "postprocess_ms",
           "result_copy_ms", "tracking_ms", "serial_write_ms", "range_poll_ms", "render_ms",
           "display_ms", "output_enqueue_ms", "loop_ms", "loop_period_ms", "age_ms", "host_frame_interval_ms")


class PerformanceSummary:
    def __init__(self, skip=30, window=4096):
        self.skip = skip
        self.seen = 0
        self.rows = deque(maxlen=window)
        self.states = Counter()
        self.first_host_ms = self.last_host_ms = None
        self.first_seq = self.last_seq = None
        self.records = self.valid = 0
        self.first_valid = False

    def add(self, row):
        self.seen += 1
        if self.seen <= self.skip:
            return
        self.rows.append({key: row.get(key) for key in TIMINGS})
        self.states[row.get("status_name", "UNKNOWN")] += 1
        self.records += 1
        self.valid += bool(row.get("valid"))
        host_ms = row.get("host_ms")
        seq = row.get("seq")
        if self.first_host_ms is None:
            self.first_host_ms, self.first_seq = host_ms, seq
            self.first_valid = bool(row.get("valid"))
        self.last_host_ms, self.last_seq = host_ms, seq

    def result(self):
        timings = {}
        for key in TIMINGS:
            values = [r[key] for r in self.rows
                      if isinstance(r[key], (float, int)) and math.isfinite(r[key])]
            if values:
                timings[key] = dict(p50=round(float(np.median(values)), 3),
                                    p95=round(float(np.percentile(values, 95)), 3))
        elapsed = ((self.last_host_ms - self.first_host_ms) / 1000
                   if self.first_host_ms is not None and self.last_host_ms is not None else 0)
        # seq advances once per processed frame. Gaps in log output are not camera skips.
        intervals = ((self.last_seq - self.first_seq) & 0xFFFFFFFF
                     if self.first_seq is not None and self.last_seq is not None else 0)
        missing = max(0, intervals + 1 - self.records) if self.records else 0
        return dict(records=self.records, skipped_warmup=min(self.skip, self.seen),
                    timing_window=len(self.rows), states=dict(self.states),
                    valid_records=self.valid,
                    processed_fps=round(intervals / elapsed, 3) if elapsed > 0 else None,
                    valid_observation_fps=(round((self.valid - int(self.first_valid)) / elapsed, 3)
                                           if elapsed > 0 and not missing else None),
                    missing_log_records=missing,
                    timings_ms=timings)

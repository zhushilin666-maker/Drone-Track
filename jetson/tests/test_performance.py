import json
from pathlib import Path
import struct
import tempfile
import unittest

from inference_config import image_size, resolve_image_size
from performance import PerformanceSummary
from benchmark_models import match_boxes
import numpy as np


class PerformanceTests(unittest.TestCase):
    def test_fixed_engine_infers_size_and_rejects_mismatch(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "model.engine"
            encoded = json.dumps({"imgsz": [480, 640], "args": {"dynamic": False}}).encode()
            path.write_bytes(struct.pack("<I", len(encoded)) + encoded + b"engine")
            self.assertEqual(resolve_image_size(path, None), [480, 640])
            self.assertEqual(resolve_image_size(path, [480, 640]), [480, 640])
            with self.assertRaisesRegex(ValueError, "重新导出"):
                resolve_image_size(path, [640])
        self.assertEqual(image_size([640]), [640, 640])
        for invalid in ([480, 640, 640], [481, 640], [0]):
            with self.assertRaises(ValueError):
                image_size(invalid)

    def test_summary_counts_processed_frames_even_when_log_drops(self):
        summary = PerformanceSummary(skip=1, window=2)
        for seq, timestamp in [(1, 0), (2, 20), (4, 60), (5, 80)]:
            summary.add(dict(seq=seq, host_ms=timestamp, status_name="TRACKING", valid=True,
                             inference_ms=seq))
        result = summary.result()
        self.assertEqual(result["records"], 3)
        self.assertEqual(result["timing_window"], 2)
        self.assertEqual(result["missing_log_records"], 1)
        self.assertAlmostEqual(result["processed_fps"], 50)
        self.assertEqual(result["timings_ms"]["inference_ms"]["p50"], 4.5)

    def test_duplicate_predictions_cannot_count_as_multiple_true_positives(self):
        predicted = np.array([[0, 0, 10, 10], [0, 0, 10, 10], [50, 50, 60, 60]])
        truth = np.array([[0, 0, 10, 10], [30, 30, 40, 40]])
        matches = match_boxes(predicted, truth)
        self.assertEqual(len(matches), 1)
        self.assertEqual(matches[0][1], 0)
        self.assertEqual(matches[0][2], 1)
        self.assertEqual(match_boxes(predicted, np.empty((0, 4))), [])


if __name__ == "__main__":
    unittest.main()

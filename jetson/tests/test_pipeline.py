"""Exercise observation validity and cleanup without GPU, UART or camera hardware."""

import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from drone_protocol import decode_observation
from drone_tracking import parser, run


class Tensor:
    def __init__(self, values):
        self.values = np.asarray(values)

    def cpu(self):
        return self

    def numpy(self):
        return self.values


class Boxes:
    data = Tensor([[12.8, 9.6, 25.6, 19.2, 0.9, 0]])
    cls = Tensor([0])
    xyxyn = Tensor([[0.2, 0.2, 0.4, 0.4]])
    conf = Tensor([0.9])

    def __len__(self):
        return 1


class PipelineTests(unittest.TestCase):
    def exercise(self, fail=False, output=False, video_fail=False, tracker="simple"):
        import cv2

        packets = []
        closed = []
        clock = [1_000_000_000]

        def now():
            clock[0] += 1_000_000
            return clock[0]

        class Model:
            calls = 0

            def predict(self, frame, **options):
                self.calls += 1
                if self.calls == 3:
                    if fail:
                        raise RuntimeError("simulated inference failure")
                    clock[0] += 200_000_000  # frame 2 is too old to control the gimbal
                return [SimpleNamespace(names={0: "drone"}, boxes=Boxes())]

        class SerialPort:
            in_waiting = 0

            def write(self, data):
                packets.append(decode_observation(data))
                return len(data)

            def close(self):
                closed.append(True)

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "input.avi"
            writer = cv2.VideoWriter(str(source), cv2.VideoWriter_fourcc(*"MJPG"), 30, (64, 48))
            self.assertTrue(writer.isOpened())
            for _ in range(3):
                writer.write(np.zeros((48, 64, 3), np.uint8))
            writer.release()
            model_path = root / "fake.pt"
            model_path.touch()
            log = root / "frames.jsonl"
            args = parser().parse_args(["--source", str(source), "--model", str(model_path),
                                        "--no-display", "--confirm-frames", "1", "--log", str(log),
                                        "--tracker", tracker, "--log-detections"])
            if output:
                args.output = root / "annotated.mp4"
            fake_modules = {"ultralytics": SimpleNamespace(YOLO=lambda *a, **kw: Model()),
                            "serial": SimpleNamespace(Serial=lambda *a, **kw: SerialPort())}
            def write_frame(worker, item):
                raise OSError("simulated disk full")

            from contextlib import nullcontext
            video_patch = patch("async_outputs.AsyncVideoWriter._write_frame", write_frame) if video_fail else nullcontext()
            with patch.dict("sys.modules", fake_modules), patch("drone_tracking.time.monotonic_ns", now), video_patch:
                if fail or video_fail:
                    with self.assertRaisesRegex(RuntimeError, "后台输出失败" if video_fail else "simulated inference"):
                        run(args)
                else:
                    run(args)
            rows = [json.loads(line) for line in log.read_text().splitlines()]
            if output and not video_fail:
                recorded = cv2.VideoCapture(str(args.output))
                count = 0
                while recorded.read()[0]:
                    count += 1
                recorded.release()
                self.assertEqual(count, len(rows))
        self.assertEqual(closed, [True])
        self.assertEqual(packets[0]["status"], 0)
        self.assertEqual(packets[-1]["status"], 4)
        return packets, rows

    def test_slow_inference_invalidates_control_coordinates(self):
        packets, rows = self.exercise()
        self.assertEqual([packet["status"] for packet in packets], [0, 1, 5, 1, 4])
        self.assertEqual(packets[1]["raw_cx"], 300000)
        self.assertEqual(packets[1]["width"], 200000)
        self.assertEqual(packets[2]["valid"], 0)
        self.assertEqual(packets[2]["cx"], 0)
        self.assertGreaterEqual(packets[2]["age_ms"], 200)
        self.assertEqual(rows[1]["box"], [0, 0, 0, 0])
        self.assertEqual([row["frame_id"] for row in rows], [1, 2, 3])
        for key in ("capture_wait_ms", "result_copy_ms", "tracking_ms", "serial_write_ms", "loop_ms"):
            self.assertTrue(all(row[key] >= 0 for row in rows), key)
        self.assertIn("association_reason", rows[0])

    def test_inference_exception_sends_stopped_and_closes_uart(self):
        packets, rows = self.exercise(fail=True)
        self.assertEqual([packet["status"] for packet in packets], [0, 1, 4])
        self.assertEqual(len(rows), 1)

    def test_offline_background_video_is_drained_and_contains_all_frames(self):
        self.exercise(output=True)

    def test_background_video_failure_sends_stopped_and_closes_uart(self):
        self.exercise(output=True, video_fail=True)

    def test_bytetrack_preserves_stale_validity_and_serial_cleanup(self):
        packets, rows = self.exercise(tracker="bytetrack")
        self.assertEqual([packet["status"] for packet in packets], [0, 1, 5, 1, 4])
        self.assertEqual(rows[0]["tracker"], "bytetrack")
        self.assertEqual(rows[0]["association_track_id"], rows[2]["association_track_id"])
        self.assertIn("trajectories", rows[0])
        self.exercise(tracker="bytetrack", fail=True)

import queue
import threading
import time
import unittest

from latest_frame import LatestFrameReader


class LatestFrameTests(unittest.TestCase):
    def make_reader(self):
        inputs = queue.Queue()
        released = threading.Event()
        reader = LatestFrameReader(inputs.get, released.set)
        self.addCleanup(lambda: (inputs.put((False, None)), reader.close()))
        return reader, inputs, released

    def test_latest_slot_skips_old_frames_and_never_repeats(self):
        reader, inputs, _ = self.make_reader()
        inputs.put((True, "first"))
        first = reader.read(timeout=1)
        self.assertEqual(first.frame_id, 1)
        inputs.put((True, "second"))
        inputs.put((True, "third"))
        deadline = time.monotonic() + 1
        while True:
            latest = reader.read(after=1, timeout=1)
            if latest.frame_id == 3:
                break
            self.assertLess(time.monotonic(), deadline)
            time.sleep(0.001)
        self.assertEqual(latest.image, "third")
        self.assertGreaterEqual(latest.host_ns, first.host_ns)
        with self.assertRaises(TimeoutError):
            reader.read(after=3, timeout=0.01)

    def test_capture_failure_propagates_and_releases(self):
        reader, inputs, released = self.make_reader()
        inputs.put((False, None))
        with self.assertRaises(RuntimeError):
            reader.read(timeout=1)
        self.assertTrue(released.wait(1))

    def test_close_returns_when_capture_unblocks(self):
        reader, inputs, released = self.make_reader()
        inputs.put((False, None))
        self.assertTrue(reader.close())
        self.assertTrue(released.is_set())

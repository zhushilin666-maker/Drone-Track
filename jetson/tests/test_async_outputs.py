import tempfile
import threading
from pathlib import Path
import json
import unittest

from async_outputs import AsyncJSONLog, AsyncSink


class AsyncOutputTests(unittest.TestCase):
    def test_slow_live_consumer_keeps_newest_without_blocking_producer(self):
        entered = threading.Event()
        unblock = threading.Event()
        seen = []

        def consume(value):
            if value == 0:
                entered.set()
                if not unblock.wait(2):
                    raise RuntimeError("test consumer was not released")
            seen.append(value)

        sink = AsyncSink(consume, capacity=2)
        try:
            sink.submit(0)
            self.assertTrue(entered.wait(1))
            for value in range(1, 6):
                sink.submit(value)
            self.assertEqual(sink.dropped, 3)
        finally:
            unblock.set()
            sink.close()
        self.assertEqual(seen, [0, 4, 5])

    def test_file_output_blocks_and_drains_without_dropping(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "frames.jsonl"
            sink = AsyncJSONLog(path, capacity=1)
            try:
                for value in range(100):
                    sink.submit({"seq": value}, block=True)
            finally:
                sink.close()
            self.assertEqual(sink.dropped, 0)
            self.assertEqual([json.loads(line)["seq"] for line in path.read_text().splitlines()],
                             list(range(100)))

    def test_consumer_failure_propagates_and_resource_closes(self):
        closed = threading.Event()

        def fail(item):
            raise OSError("disk full")

        sink = AsyncSink(fail, closed.set)
        sink.submit(1)
        self.assertTrue(closed.wait(1))
        with self.assertRaisesRegex(RuntimeError, "后台输出失败"):
            sink.check()
        with self.assertRaises(RuntimeError):
            sink.close()


if __name__ == "__main__":
    unittest.main()

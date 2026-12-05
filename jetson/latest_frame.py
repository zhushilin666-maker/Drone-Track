"""Single-slot camera reader: replace old frames instead of queuing them."""

from dataclasses import dataclass
import threading
import time


@dataclass
class Frame:
    image: object
    frame_id: int
    host_ns: int  # monotonic host time immediately AFTER read; not exposure time


class LatestFrameReader:
    def __init__(self, read, release):
        self._read = read
        self._release = release
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._frame = None
        self._error = None
        self._thread = threading.Thread(target=self._capture, name="latest-camera-frame", daemon=True)
        self._thread.start()

    def _capture(self):
        sequence = 0
        try:
            while not self._stop.is_set():
                success, image = self._read()
                host_ns = time.monotonic_ns()
                if not success or image is None:
                    raise RuntimeError("相机/视频流读取失败")
                sequence += 1
                with self._condition:
                    self._frame = Frame(image, sequence, host_ns)
                    self._condition.notify_all()
        except Exception as exc:
            with self._condition:
                self._error = exc
                self._condition.notify_all()
        finally:
            self._release()

    def read(self, after=0, timeout=2.0):
        deadline = time.monotonic() + timeout
        with self._condition:
            while True:
                if self._error is not None:
                    raise RuntimeError("相机采集线程失败") from self._error
                if self._stop.is_set():
                    raise RuntimeError("相机采集已停止")
                if self._frame is not None and self._frame.frame_id > after:
                    return self._frame
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("等待新相机帧超时")
                self._condition.wait(remaining)

    def close(self):
        self._stop.set()
        with self._condition:
            self._condition.notify_all()
        # Release occurs in the reader thread, never concurrently with VideoCapture.read().
        self._thread.join(timeout=1.0)
        return not self._thread.is_alive()

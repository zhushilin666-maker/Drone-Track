"""Bounded output workers: live inputs discard old work; file replay can block."""

from collections import deque
import json
from pathlib import Path
import threading
import time


class AsyncSink:
    def __init__(self, consume, close=lambda: None, capacity=2, name="output"):
        if capacity < 1:
            raise ValueError("Output capacity must be positive")
        self._consume = consume
        self._close = close
        self._capacity = capacity
        self._name = name
        self._pending = deque()
        self._condition = threading.Condition()
        self._closing = False
        self._error = None
        self._dropped = 0
        self._thread = threading.Thread(target=self._run, name=name, daemon=True)
        self._thread.start()

    @property
    def dropped(self):
        with self._condition:
            return self._dropped

    def _check_locked(self):
        if self._error is not None:
            raise RuntimeError(f"{self._name} 后台输出失败: {self._error}") from self._error

    def check(self):
        with self._condition:
            self._check_locked()

    def submit(self, item, block=False):
        with self._condition:
            while True:
                self._check_locked()
                if self._closing:
                    raise RuntimeError(f"{self._name} 已关闭")
                if len(self._pending) < self._capacity:
                    break
                if not block:
                    self._pending.popleft()
                    self._dropped += 1
                    break
                self._condition.wait()
            self._pending.append(item)
            self._condition.notify_all()

    def _run(self):
        try:
            while True:
                with self._condition:
                    while not self._pending and not self._closing:
                        self._condition.wait()
                    if not self._pending:
                        break
                    item = self._pending.popleft()
                    self._condition.notify_all()
                self._consume(item)
        except Exception as exc:
            with self._condition:
                self._error = exc
                self._condition.notify_all()
        finally:
            try:
                self._close()
            except Exception as exc:
                with self._condition:
                    if self._error is None:
                        self._error = exc
                    self._condition.notify_all()

    def close(self, timeout=5.0):
        with self._condition:
            self._closing = True
            self._condition.notify_all()
        self._thread.join(timeout=timeout)
        if self._thread.is_alive():
            raise RuntimeError(f"{self._name} 关闭超时，仍有后台输出未完成")
        self.check()


class AsyncJSONLog(AsyncSink):
    def __init__(self, path, capacity=256):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        self._file = path.open("w", encoding="utf-8", buffering=65536)
        self._last_flush = time.perf_counter()
        super().__init__(self._write_record, self._file.close, capacity, "JSONL")

    def _write_record(self, record):
        self._file.write(json.dumps(record, ensure_ascii=False) + "\n")
        now = time.perf_counter()
        if now - self._last_flush >= 1.0:
            self._file.flush()
            self._last_flush = now


class AsyncVideoWriter(AsyncSink):
    def __init__(self, cv2, path, fps, render, capacity=2):
        self._cv2 = cv2
        self._path = Path(path)
        self._fps = fps
        self._render = render
        self._writer = None
        self._path.parent.mkdir(parents=True, exist_ok=True)
        super().__init__(self._write_frame, self._release, capacity, "录像")

    def _write_frame(self, item):
        image = self._render(item)
        if self._writer is None:
            cv2 = self._cv2
            self._writer = cv2.VideoWriter(str(self._path), cv2.VideoWriter_fourcc(*"mp4v"),
                                           self._fps, (image.shape[1], image.shape[0]))
            if not self._writer.isOpened():
                raise RuntimeError(f"无法创建输出视频: {self._path}")
        self._writer.write(image)

    def _release(self):
        if self._writer is not None:
            self._writer.release()

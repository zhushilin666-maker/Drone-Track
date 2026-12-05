"""Full-duplex F407 UART receiver: $DIMU v1 + $DRNG v1 demux, T1-T4 alignment, gyro integration."""

import binascii
from collections import deque
import math
import os
import select
import threading
import time

import numpy as np

from range_protocol import RangeReceiver, decode_range

DIMU_FIELDS = (
    "version", "report_seq", "have_echo", "dtrk_seq", "dtrk_rx_ms",
    "sampled_ms", "tx_ms", "valid",
    "ax", "ay", "az", "gx", "gy", "gz", "roll", "pitch", "yaw",
)
MDPS_TO_RAD_S = math.pi / 180000.0


def uint32_sub(a, b):
    return (int(a) - int(b)) & 0xFFFFFFFF


def _is_signed_int(raw):
    if not raw:
        return False
    if raw[0:1] in (b"+", b"-"):
        return len(raw) > 1 and raw[1:].isdigit()
    return raw.isdigit()


def decode_dimu(packet):
    """Strict decoder for $DIMU v1 packets."""
    if len(packet) > 256 or not packet.startswith(b"$DIMU,") or not packet.endswith(b"\r\n"):
        raise ValueError("Invalid DIMU framing")
    try:
        payload, checksum = packet[1:-2].split(b"*")
    except ValueError as exc:
        raise ValueError("Invalid DIMU checksum delimiter") from exc
    if (len(checksum) != 4 or any(c not in b"0123456789ABCDEF" for c in checksum)
            or binascii.crc_hqx(payload, 0xFFFF) != int(checksum, 16)):
        raise ValueError("Invalid DIMU CRC")
    fields = payload.split(b",")[1:]
    if len(fields) != len(DIMU_FIELDS):
        raise ValueError("Invalid DIMU field count")
    # First 8 fields are unsigned integers; last 9 fields are signed integers.
    if any(not f.isdigit() for f in fields[:8]) or any(not _is_signed_int(f) for f in fields[8:]):
        raise ValueError("Invalid DIMU field syntax")
    values = list(map(int, fields))
    data = dict(zip(DIMU_FIELDS, values))
    if data["version"] != 1 or any(v > 0xFFFFFFFF for v in values[:8]):
        raise ValueError("Invalid DIMU version or uint32 overflow")
    if data["have_echo"] not in (0, 1) or data["valid"] not in (0, 1):
        raise ValueError("Invalid DIMU flags")
    return data


class F407SerialReceiver:
    """Dedicated UART RX thread for $DIMU and $DRNG with accurate T4 timestamping."""

    def __init__(self, port, started_ns, baudrate=460800, max_window_ms=20.0,
                 max_proc_ms=200.0, max_age_ms=200.0):
        self._port = port
        self._started_ns = started_ns
        self._baudrate = float(baudrate)
        self._max_window_ms = float(max_window_ms)
        self._max_proc_ms = float(max_proc_ms)
        self._max_age_ms = float(max_age_ms)

        self._lock = threading.Lock()
        self._io_lock = threading.Lock()
        self._stop = threading.Event()
        self._buffer = bytearray()

        # DTRK TX history: seq -> (t1_ms, packet_len)
        self._dtrk_tx = {}
        self._dtrk_order = deque(maxlen=128)

        # Aligned IMU samples: (t_sample_host_ms, gx_rad, gy_rad, gz_rad)
        self._imu_samples = deque(maxlen=512)
        self._last_sampled_ms = None
        self._last_valid_host_ms = None
        self._last_window_ms = None
        self._last_gyro_rad_s = (0.0, 0.0, 0.0)
        self._imu_rx_count = 0
        self._imu_paired_count = 0
        self._error = None

        self.range_receiver = RangeReceiver()
        self._thread = None
        if self._port is not None:
            self._thread = threading.Thread(target=self._run, name="f407-uart-rx", daemon=True)
            self._thread.start()

    def record_dtrk_tx(self, seq, t1_ms, packet_len):
        """Record host monotonic ms (relative to started_ns) right before writing $DTRK."""
        seq = int(seq) & 0xFFFFFFFF
        with self._lock:
            if len(self._dtrk_order) == self._dtrk_order.maxlen:
                oldest = self._dtrk_order[0]
                self._dtrk_tx.pop(oldest, None)
            self._dtrk_order.append(seq)
            self._dtrk_tx[seq] = (float(t1_ms), int(packet_len))

    def _estimate_sample_host_ms(self, data, dimu_len, t4_ms):
        if not data["have_echo"] or not data["valid"]:
            return None, None
        tx_info = self._dtrk_tx.get(data["dtrk_seq"])
        if tx_info is None:
            return None, None
        t1_ms, dtrk_len = tx_info
        dtrk_wire_ms = dtrk_len * 10000.0 / self._baudrate
        dimu_wire_ms = dimu_len * 10000.0 / self._baudrate

        dt_proc = uint32_sub(data["tx_ms"], data["dtrk_rx_ms"])
        dt_age = uint32_sub(data["tx_ms"], data["sampled_ms"])
        if dt_proc > self._max_proc_ms or dt_age > self._max_age_ms:
            return None, None

        lower = t1_ms + dtrk_wire_ms + dt_proc
        upper = t4_ms - dimu_wire_ms
        window_ms = upper - lower
        # Allow -2ms margin for MCU 1ms clock quantization; reject overly wide windows.
        if window_ms < -2.0 or window_ms > self._max_window_ms:
            return None, None
        t3_host_ms = 0.5 * (lower + upper)
        return t3_host_ms - dt_age, window_ms

    def _handle_packet(self, packet, t4_ns):
        if packet.startswith(b"$DRNG,"):
            now_s = t4_ns / 1e9
            try:
                decoded = decode_range(packet)
            except ValueError:
                return
            with self._lock:
                self.range_receiver.latest = decoded
                self.range_receiver.received_at = now_s
            return

        if packet.startswith(b"$DIMU,"):
            try:
                data = decode_dimu(packet)
            except ValueError:
                return
            t4_ms = (t4_ns - self._started_ns) / 1e6
            with self._lock:
                self._imu_rx_count += 1
                t_sample_ms, window_ms = self._estimate_sample_host_ms(data, len(packet), t4_ms)
                if t_sample_ms is None:
                    return
                # Skip duplicate report of the same I2C snapshot.
                if self._last_sampled_ms == data["sampled_ms"]:
                    self._last_window_ms = window_ms
                    return
                # Reset ring buffer on large backward jump (e.g., MCU reboot).
                if self._imu_samples and t_sample_ms < self._imu_samples[-1][0] - 50.0:
                    self._imu_samples.clear()
                if self._imu_samples and t_sample_ms <= self._imu_samples[-1][0]:
                    # Minor T1-T4 quantization jitter (<= 5ms): preserve the new snapshot monotonically.
                    if self._imu_samples[-1][0] - t_sample_ms <= 5.0:
                        t_sample_ms = self._imu_samples[-1][0] + 0.1
                    else:
                        return
                gx = data["gx"] * MDPS_TO_RAD_S
                gy = data["gy"] * MDPS_TO_RAD_S
                gz = data["gz"] * MDPS_TO_RAD_S
                self._imu_samples.append((t_sample_ms, gx, gy, gz))
                self._last_sampled_ms = data["sampled_ms"]
                self._last_valid_host_ms = t_sample_ms
                self._last_window_ms = window_ms
                self._last_gyro_rad_s = (gx, gy, gz)
                self._imu_paired_count += 1

    def feed(self, chunk, now_ns=None):
        """Feed raw UART bytes (also usable in unit tests without a serial port)."""
        t4_ns = time.monotonic_ns() if now_ns is None else now_ns
        for byte in chunk:
            if byte == ord("$"):
                self._buffer.clear()
            if not self._buffer and byte != ord("$"):
                continue
            self._buffer.append(byte)
            if len(self._buffer) > 256:
                self._buffer.clear()
            elif self._buffer.endswith(b"\r\n"):
                self._handle_packet(bytes(self._buffer), t4_ns)
                self._buffer.clear()

    def write_packet(self, packet):
        """Thread-safe serial TX sharing the port with the RX thread."""
        with self._io_lock:
            return self._port.write(packet)

    def _run(self):
        use_select = os.name == "posix" and hasattr(self._port, "fileno")
        try:
            while not self._stop.is_set():
                if use_select:
                    try:
                        ready, _, _ = select.select([self._port.fileno()], [], [], 0.005)
                    except (OSError, ValueError):
                        use_select = False
                        continue
                    if not ready:
                        continue
                    with self._io_lock:
                        waiting = self._port.in_waiting
                        chunk = self._port.read(min(waiting, 4096) if waiting else 1)
                else:
                    with self._io_lock:
                        waiting = self._port.in_waiting
                        chunk = self._port.read(min(waiting, 4096)) if waiting else b""
                    if not chunk:
                        time.sleep(0.001)
                        continue
                if chunk:
                    self.feed(chunk, time.monotonic_ns())
        except Exception as exc:
            with self._lock:
                self._error = exc

    def integrate_gyro(self, t_start_ms, t_end_ms, max_gap_ms=80.0):
        """Trapezoidal integration of IMU angular velocity (rad/s) over [t_start_ms, t_end_ms].

        Returns (np.ndarray([dx, dy, dz]), sample_count) or (None, 0) if coverage is invalid.
        """
        if t_end_ms <= t_start_ms or (t_end_ms - t_start_ms) > max_gap_ms * 2:
            return None, 0
        with self._lock:
            samples = list(self._imu_samples)
        if not samples:
            return None, 0

        # Reject stale/non-overlapping buffers: samples must overlap [t_start_ms, t_end_ms]
        # and stay within max_gap_ms of both interval endpoints.
        if samples[-1][0] < t_start_ms or samples[0][0] > t_end_ms:
            return None, 0
        if t_end_ms - samples[-1][0] > max_gap_ms or samples[0][0] - t_start_ms > max_gap_ms:
            return None, 0

        # Build time-clamped knots covering [t_start_ms, t_end_ms].
        def interp_gyro(t_query):
            if t_query <= samples[0][0]:
                return np.array(samples[0][1:], dtype=np.float64)
            if t_query >= samples[-1][0]:
                return np.array(samples[-1][1:], dtype=np.float64)
            # Linear search from the right (samples are recent).
            for i in range(len(samples) - 1, 0, -1):
                t0 = samples[i - 1][0]
                t1 = samples[i][0]
                if t0 <= t_query <= t1:
                    alpha = (t_query - t0) / max(t1 - t0, 1e-9)
                    g0 = np.array(samples[i - 1][1:], dtype=np.float64)
                    g1 = np.array(samples[i][1:], dtype=np.float64)
                    return g0 + alpha * (g1 - g0)
            return np.array(samples[-1][1:], dtype=np.float64)

        knots_t = [t_start_ms]
        knots_g = [interp_gyro(t_start_ms)]
        inside = 0
        for s in samples:
            if t_start_ms <= s[0] <= t_end_ms:
                if t_start_ms < s[0] < t_end_ms:
                    knots_t.append(s[0])
                    knots_g.append(np.array(s[1:], dtype=np.float64))
                inside += 1
        knots_t.append(t_end_ms)
        knots_g.append(interp_gyro(t_end_ms))

        # If no sample lies inside [t_start_ms, t_end_ms], require valid bracketing samples.
        if inside == 0 and not (samples[0][0] <= t_start_ms and samples[-1][0] >= t_end_ms):
            return None, 0

        d_theta = np.zeros(3, dtype=np.float64)
        for i in range(len(knots_t) - 1):
            dt_s = (knots_t[i + 1] - knots_t[i]) * 1e-3
            d_theta += 0.5 * (knots_g[i] + knots_g[i + 1]) * dt_s
        return d_theta, max(1, inside)

    def range_label(self):
        with self._lock:
            return self.range_receiver.label()

    def imu_status(self):
        with self._lock:
            return dict(
                rx_count=self._imu_rx_count,
                paired_count=self._imu_paired_count,
                window_ms=self._last_window_ms,
                gyro_rad_s=self._last_gyro_rad_s,
                error=self._error,
            )

    def close(self, timeout=1.0):
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=timeout)

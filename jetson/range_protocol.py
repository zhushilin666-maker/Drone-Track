"""Bounded DRNG v1 stream decoder for the F407 UART return channel."""

import binascii
import time

FIELDS = ("version", "seq", "mcu_ms", "sample_seq", "age_ms", "enabled", "seen",
          "valid", "distance_mm", "function", "status")


def decode_range(packet):
    if len(packet) > 256 or not packet.startswith(b"$DRNG,") or not packet.endswith(b"\r\n"):
        raise ValueError("Invalid DRNG framing")
    payload, checksum = packet[1:-2].split(b"*")
    if (len(checksum) != 4 or any(c not in b"0123456789ABCDEF" for c in checksum)
            or binascii.crc_hqx(payload, 0xFFFF) != int(checksum, 16)):
        raise ValueError("Invalid DRNG CRC")
    fields = payload.split(b",")[1:]
    if len(fields) != len(FIELDS) or any(not f.isdigit() for f in fields):
        raise ValueError("Invalid DRNG fields")
    values = list(map(int, fields))
    data = dict(zip(FIELDS, values))
    if data["version"] != 1 or any(v > 0xFFFFFFFF for v in values):
        raise ValueError("Invalid DRNG version or integer")
    if any(data[k] not in (0, 1) for k in ("enabled", "seen", "valid")):
        raise ValueError("Invalid DRNG flags")
    if data["function"] not in (0, 136, 137) or data["status"] > 255:
        raise ValueError("Invalid sensor result")
    expected_valid = bool(data["enabled"] and data["seen"] and data["status"] == 1
                          and data["age_ms"] <= 1000)
    if data["valid"] != expected_valid:
        raise ValueError("Inconsistent DRNG validity")
    if (data["distance_mm"] > 6553500 or data["distance_mm"] % 100
            or (not data["valid"] and data["distance_mm"] != 0)):
        raise ValueError("Invalid DRNG distance")
    return data


class RangeReceiver:
    def __init__(self):
        self.buffer = bytearray()
        self.latest = None
        self.received_at = 0.0

    def feed(self, chunk, now=None):
        now = time.monotonic() if now is None else now
        for byte in chunk:
            if byte == ord("$"):
                self.buffer.clear()
            if not self.buffer and byte != ord("$"):
                continue
            self.buffer.append(byte)
            if len(self.buffer) > 256:
                self.buffer.clear()
            elif self.buffer.endswith(b"\r\n"):
                try:
                    self.latest = decode_range(bytes(self.buffer))
                    self.received_at = now
                except ValueError:
                    pass
                self.buffer.clear()

    def poll(self, port):
        # Read only queued bytes; never wait for the next measurement in the vision loop.
        waiting = port.in_waiting
        if waiting:
            self.feed(port.read(min(waiting, 4096)))

    def label(self, now=None):
        now = time.monotonic() if now is None else now
        data = self.latest
        if data is None:
            return "Range: -- m (no data)"
        elapsed = max(0.0, now - self.received_at)
        if elapsed > 1.0:
            return "Range: -- m (timeout)"
        if not data["enabled"]:
            return "Range: -- m (off)"
        if not data["seen"]:
            return "Range: -- m (waiting)"
        if data["age_ms"] + elapsed * 1000 > 1000:
            return "Range: -- m (stale)"
        if not data["valid"]:
            return "Range: -- m (invalid)"
        return f"Range: {data['distance_mm'] / 1000:.1f} m"

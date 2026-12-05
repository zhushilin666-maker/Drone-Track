"""DTRK v1 ASCII observation packets. No motor commands or angle estimates."""

import binascii

from tracking_core import Status

FIELDS = ("version", "seq", "frame_id", "host_ms", "age_ms", "status", "valid", "track_id",
          "raw_cx", "raw_cy", "cx", "cy", "width", "height", "confidence")
SCALE = 1_000_000


def encode_observation(track, seq, frame_id, host_ms, age_ms):
    values = [1, seq & 0xFFFFFFFF, frame_id & 0xFFFFFFFF, host_ms & 0xFFFFFFFF,
              min(0xFFFFFFFF, max(0, int(age_ms))), int(track.status), int(track.valid), track.track_id & 0xFFFFFFFF]
    coordinates = [0] * 7
    if track.valid:
        x1, y1, x2, y2 = track.box
        coordinates = [round(v * SCALE) for v in (*track.raw_center, *track.center,
                                                 x2 - x1, y2 - y1, track.confidence)]
    payload = ("DTRK," + ",".join(str(v) for v in values + coordinates)).encode("ascii")
    checksum = binascii.crc_hqx(payload, 0xFFFF)
    return b"$" + payload + f"*{checksum:04X}\r\n".encode("ascii")


def decode_observation(packet):
    """Strict reference decoder for tests and host-side serial tools."""
    if len(packet) > 256 or not packet.startswith(b"$DTRK,") or not packet.endswith(b"\r\n"):
        raise ValueError("Invalid packet framing")
    try:
        payload, checksum = packet[1:-2].split(b"*")
        if len(checksum) != 4 or binascii.crc_hqx(payload, 0xFFFF) != int(checksum, 16):
            raise ValueError("CRC mismatch")
        fields = payload.split(b",")[1:]
        if len(fields) != len(FIELDS) or any(not field.isdigit() for field in fields):
            raise ValueError("Invalid fields")
        values = list(map(int, fields))
    except (ValueError, OverflowError) as exc:
        raise ValueError("Invalid DTRK packet") from exc
    result = dict(zip(FIELDS, values))
    if result["version"] != 1 or any(v > 0xFFFFFFFF for v in values):
        raise ValueError("Unsupported version or integer overflow")
    if result["status"] not in set(Status) or result["valid"] != int(result["status"] == Status.TRACKING):
        raise ValueError("Inconsistent observation state")
    coordinates = values[8:]
    if any(v > SCALE for v in coordinates) or (not result["valid"] and any(coordinates)):
        raise ValueError("Invalid coordinates")
    return result

import binascii
import unittest

from drone_protocol import decode_observation, encode_observation
from tracking_core import Status, Track


class ProtocolTests(unittest.TestCase):
    def test_crc_reference_vector(self):
        self.assertEqual(binascii.crc_hqx(b"123456789", 0xFFFF), 0x29B1)

    def test_roundtrip_raw_and_smoothed_positions(self):
        track = Track(Status.TRACKING, (0.1, 0.2, 0.3, 0.4), (0.2, 0.3, 0.4, 0.5), 0.87, 7)
        packet = encode_observation(track, 12, 34, 5678, 24)
        fields = decode_observation(packet)
        self.assertEqual(fields["raw_cx"], 300000)
        self.assertEqual(fields["cx"], 200000)
        self.assertEqual(fields["width"], 200000)
        self.assertEqual(fields["confidence"], 870000)
        self.assertEqual(fields["host_ms"], 5678)
        self.assertEqual(fields["frame_id"], 34)
        self.assertLess(len(packet), 256)

    def test_all_invalid_states_zero_even_with_accidental_old_coordinates(self):
        for status in Status:
            if status == Status.TRACKING:
                continue
            track = Track(status, (0.1, 0.2, 0.3, 0.4), (0.1, 0.2, 0.3, 0.4), 0.99, 8)
            result = decode_observation(encode_observation(track, 0, 1, 0, 0))
            self.assertEqual(result["valid"], 0)
            for field in ("raw_cx", "raw_cy", "cx", "cy", "width", "height", "confidence"):
                self.assertEqual(result[field], 0)

    def test_corruption_truncation_and_missing_terminator_rejected(self):
        packet = encode_observation(Track(), 0, 0, 0, 0)
        for broken in (packet.replace(b"DTRK,1", b"DTRK,2"), packet[:-2], packet[1:], packet[:20]):
            with self.assertRaises(ValueError):
                decode_observation(broken)

    def test_counter_wrap(self):
        result = decode_observation(encode_observation(Track(), 2**32 + 3, 2**32 + 5, 2**32 + 8, 0))
        self.assertEqual((result["seq"], result["frame_id"], result["host_ms"]), (3, 5, 8))

    def test_inconsistent_validity_rejected_even_with_correct_crc(self):
        payload = b"DTRK,1,0,0,0,0,2,1,0,0,0,0,0,0,0,0"
        packet = b"$" + payload + f"*{binascii.crc_hqx(payload, 0xFFFF):04X}\r\n".encode()
        with self.assertRaises(ValueError):
            decode_observation(packet)

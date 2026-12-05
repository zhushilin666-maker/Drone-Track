import binascii
import unittest

from range_protocol import RangeReceiver, decode_range


EXAMPLE = b"$DRNG,1,0,1000,7,24,1,1,1,12300,137,1*959B\r\n"


def packet(payload):
    return b"$" + payload + f"*{binascii.crc_hqx(payload, 0xFFFF):04X}\r\n".encode()


class RangeTests(unittest.TestCase):
    def test_protocol_example_and_meter_display(self):
        self.assertEqual(decode_range(EXAMPLE)["distance_mm"], 12300)
        receiver = RangeReceiver()
        receiver.feed(EXAMPLE, now=10)
        self.assertEqual(receiver.label(now=10), "Range: 12.3 m")
        self.assertIn("stale", receiver.label(now=10.98))
        self.assertIn("timeout", receiver.label(now=11.01))

    def test_noise_fragmentation_corruption_and_resync(self):
        receiver = RangeReceiver()
        receiver.feed(b"boot\r\n$partial" + EXAMPLE[:20], now=1)
        self.assertIsNone(receiver.latest)
        receiver.feed(EXAMPLE[20:], now=2)
        self.assertEqual(receiver.latest["sample_seq"], 7)
        receiver.feed(EXAMPLE.replace(b"12300", b"99900"), now=3)
        self.assertEqual(receiver.received_at, 2)
        receiver.feed(b"$" + b"x" * 1000, now=4)
        self.assertLessEqual(len(receiver.buffer), 256)
        receiver.feed(EXAMPLE + EXAMPLE, now=5)
        self.assertEqual(receiver.received_at, 5)

    def test_invalid_and_disabled_results(self):
        receiver = RangeReceiver()
        receiver.feed(packet(b"DRNG,1,1,1000,7,24,0,1,0,0,137,1"), now=0)
        self.assertIn("off", receiver.label(now=0))
        receiver.feed(packet(b"DRNG,1,2,1100,8,24,1,1,0,0,137,2"), now=0)
        self.assertIn("invalid", receiver.label(now=0))
        receiver.feed(packet(b"DRNG,1,3,1200,8,4294967295,1,0,0,0,0,0"), now=0)
        self.assertIn("waiting", receiver.label(now=0))
        with self.assertRaises(ValueError):
            decode_range(packet(b"DRNG,1,1,1000,7,24,0,1,0,12300,137,1"))

    def test_repeated_sample_does_not_reset_measurement_age(self):
        receiver = RangeReceiver()
        receiver.feed(EXAMPLE, now=0)
        receiver.feed(packet(b"DRNG,1,1,1900,7,924,1,1,1,12300,137,1"), now=0.9)
        self.assertIn("stale", receiver.label(now=0.99))

    def test_poll_only_reads_available_bytes(self):
        class Port:
            in_waiting = len(EXAMPLE)

            def read(self, size):
                assert size == len(EXAMPLE)
                return EXAMPLE

        receiver = RangeReceiver()
        receiver.poll(Port())
        self.assertEqual(receiver.latest["distance_mm"], 12300)

import unittest

import numpy as np

from tensorrt_detector import decode_output, letterbox


class TensorRTPostprocessTests(unittest.TestCase):
    def test_nms_removes_duplicate_and_maps_padding_back(self):
        import cv2
        raw = np.array([[320, 321, 100], [320, 320, 100], [128, 128, 20],
                        [128, 128, 20], [0.9, 0.8, 0.05]], dtype=np.float32)
        result = decode_output(raw, (480, 640), [640, 640], 0.25, 0.45, 50, cv2)
        self.assertEqual(result.shape, (1, 6))
        np.testing.assert_allclose(result[0], [256, 176, 384, 304, 0.9, 0], atol=1e-5)

    def test_no_detections_and_clipping(self):
        import cv2
        raw = np.array([[5], [5], [20], [20], [0.8]], dtype=np.float32)
        self.assertEqual(decode_output(raw, (480, 640), [480, 640], 0.9, 0.45, 50, cv2).shape, (0, 6))
        result = decode_output(raw, (480, 640), [480, 640], 0.1, 0.45, 50, cv2)
        np.testing.assert_allclose(result[0, :4], [0, 0, 15, 15])

    def test_letterbox_uses_centered_padding(self):
        import cv2
        image = np.zeros((480, 640, 3), np.uint8)
        result = letterbox(image, [640, 640], cv2)
        self.assertEqual(result.shape, (640, 640, 3))
        self.assertTrue((result[:80] == 114).all())
        self.assertTrue((result[80:560] == 0).all())
        self.assertTrue((result[560:] == 114).all())


if __name__ == "__main__":
    unittest.main()

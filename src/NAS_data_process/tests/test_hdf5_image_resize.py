import unittest
from pathlib import Path
from unittest import mock

import numpy as np

from data_tool_app.hdf5_export import read_images


class _FakeCv2:
    IMREAD_UNCHANGED = -1
    IMREAD_COLOR = 1
    INTER_NEAREST = 0

    def __init__(self):
        self.resize_calls = []

    def resize(self, image, size, interpolation):
        self.resize_calls.append((size, interpolation))
        width, height = size
        # Match OpenCV's behavior of returning HxW for a single-channel image.
        return np.full((height, width), image[0, 0, 0], dtype=image.dtype)


class Hdf5ImageResizeTests(unittest.TestCase):
    def _read_gray(self, source):
        fake_cv2 = _FakeCv2()
        with mock.patch("data_tool_app.hdf5_export._require_cv2", return_value=fake_cv2):
            with mock.patch("data_tool_app.hdf5_export._read_image_path", return_value=source):
                result = read_images(
                    [Path("gray.png")],
                    is_png=True,
                    preserve_dtype=False,
                    bgr_to_rgb=True,
                    target_hw=(360, 640),
                    max_content_hw=(360, 360),
                )
        return result, fake_cv2

    def test_large_square_is_resized_then_centered(self):
        source = np.full((720, 720), 7, dtype=np.uint16)

        result, fake_cv2 = self._read_gray(source)

        self.assertEqual(result.shape, (1, 360, 640, 1))
        self.assertEqual(result.dtype, np.uint8)
        self.assertEqual(fake_cv2.resize_calls, [((360, 360), fake_cv2.INTER_NEAREST)])
        self.assertTrue(np.all(result[0, :, 140:500, 0] == 7))
        self.assertTrue(np.all(result[0, :, :140, 0] == 0))
        self.assertTrue(np.all(result[0, :, 500:, 0] == 0))

    def test_non_square_images_are_resized_proportionally(self):
        cases = [
            ((300, 500), (360, 216), (72, 140)),
            ((500, 300), (216, 360), (0, 212)),
        ]
        for source_hw, expected_resize_wh, expected_top_left in cases:
            with self.subTest(source_hw=source_hw):
                source = np.full(source_hw, 9, dtype=np.uint8)

                result, fake_cv2 = self._read_gray(source)

                self.assertEqual(fake_cv2.resize_calls, [(expected_resize_wh, fake_cv2.INTER_NEAREST)])
                top, left = expected_top_left
                resized_width, resized_height = expected_resize_wh
                content = result[0, top:top + resized_height, left:left + resized_width, 0]
                self.assertEqual(content.shape, (resized_height, resized_width))
                self.assertTrue(np.all(content == 9))
                self.assertEqual(np.count_nonzero(result), resized_height * resized_width)

    def test_small_and_boundary_images_are_only_padded(self):
        cases = [
            ((120, 200), (120, 220)),
            ((360, 360), (0, 140)),
        ]
        for source_hw, expected_top_left in cases:
            with self.subTest(source_hw=source_hw):
                source = np.full(source_hw, 5, dtype=np.uint8)

                result, fake_cv2 = self._read_gray(source)

                self.assertEqual(fake_cv2.resize_calls, [])
                top, left = expected_top_left
                height, width = source_hw
                content = result[0, top:top + height, left:left + width, 0]
                self.assertTrue(np.all(content == 5))
                self.assertEqual(np.count_nonzero(result), height * width)


if __name__ == "__main__":
    unittest.main()

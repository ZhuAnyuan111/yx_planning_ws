"""单帧充满度估计器测试：合成掩码覆盖空/半/满/冒尖与五重门控。"""

import os
import sys
import unittest

import numpy as np

sys.path.insert(
    0, os.path.join(os.path.dirname(__file__), "..", "src")
)

from bucket_fill_vision.fill_ratio_estimator import (  # noqa: E402
    EstimatorConfig,
    FillLevel,
    FillRatioEstimator,
    FillStatus,
    level_of,
    polygon_mask,
)

SIZE = 64
# 斗口四边形：裁剪图中央 32x32 正方形。
OPENING = np.array([[16, 16], [48, 16], [48, 48], [16, 48]], dtype=np.float64)
BUCKET_BOX = (8.0, 8.0, 56.0, 56.0)
METERS_PER_PX = 0.01
DEPTH = 0.9


def make_scene(material_rows=None, heap=False, rim=True, body=True):
    seg = np.zeros((SIZE, SIZE), dtype=np.uint8)
    if body:
        seg[50:62, 8:56] = 1
    if rim:
        seg[14:16, 14:50] = 3
        seg[48:50, 14:50] = 3
    if material_rows is not None:
        y0, y1 = material_rows
        seg[y0:y1, 16:48] = 2
    if heap:
        seg[8:16, 20:44] = 2
    conf = np.full((SIZE, SIZE), 0.9, dtype=np.float32)
    return seg, conf


class TestHelpers(unittest.TestCase):
    def test_polygon_mask_unit_square(self):
        poly = np.array([[10, 10], [20, 10], [20, 20], [10, 20]], dtype=np.float64)
        mask = polygon_mask(poly, 32, 32)
        self.assertEqual(int(mask.sum()), 100)
        self.assertTrue(mask[15, 15])
        self.assertFalse(mask[5, 5])

    def test_level_boundaries(self):
        thresholds = (0.15, 0.40, 0.70, 0.95)
        self.assertEqual(level_of(0.0, thresholds), FillLevel.EMPTY)
        self.assertEqual(level_of(0.15, thresholds), FillLevel.LOW)
        self.assertEqual(level_of(0.40, thresholds), FillLevel.HALF)
        self.assertEqual(level_of(0.70, thresholds), FillLevel.FULL)
        self.assertEqual(level_of(0.95, thresholds), FillLevel.HEAPED)
        self.assertEqual(level_of(1.0, thresholds), FillLevel.HEAPED)

    def test_invalid_config_rejected(self):
        with self.assertRaises(ValueError):
            FillRatioEstimator(EstimatorConfig(level_thresholds=(0.5, 0.4, 0.7, 0.95)))
        with self.assertRaises(ValueError):
            FillRatioEstimator(EstimatorConfig(level_thresholds=(0.5, 0.4)))


class TestFillComputation(unittest.TestCase):
    def setUp(self):
        self.estimator = FillRatioEstimator()

    def _update(self, seg, conf, **kwargs):
        params = dict(
            opening_poly_px=OPENING,
            bucket_box_px=BUCKET_BOX,
            meters_per_px=METERS_PER_PX,
            bucket_depth_m=DEPTH,
        )
        params.update(kwargs)
        return self.estimator.update(seg, conf, **params)

    def test_empty_bucket(self):
        seg, conf = make_scene()
        estimate = self._update(seg, conf)
        self.assertTrue(estimate.valid)
        self.assertEqual(estimate.status, FillStatus.OK)
        self.assertAlmostEqual(estimate.raw_fill_ratio, 0.0, places=6)
        self.assertEqual(estimate.fill_level, FillLevel.EMPTY)

    def test_half_bucket(self):
        seg, conf = make_scene(material_rows=(32, 48))
        estimate = self._update(seg, conf)
        self.assertTrue(estimate.valid)
        self.assertAlmostEqual(estimate.material_ratio, 0.5, places=6)
        self.assertAlmostEqual(estimate.raw_fill_ratio, 0.45, places=6)
        self.assertEqual(estimate.fill_level, FillLevel.HALF)

    def test_full_flush_bucket(self):
        seg, conf = make_scene(material_rows=(16, 48))
        estimate = self._update(seg, conf)
        self.assertTrue(estimate.valid)
        self.assertAlmostEqual(estimate.material_ratio, 1.0, places=6)
        self.assertAlmostEqual(estimate.raw_fill_ratio, 0.9, places=6)
        self.assertEqual(estimate.fill_level, FillLevel.FULL)

    def test_heaped_bucket(self):
        seg, conf = make_scene(material_rows=(16, 48), heap=True)
        estimate = self._update(seg, conf)
        self.assertTrue(estimate.valid)
        self.assertGreater(estimate.heap_norm, 0.1)
        self.assertAlmostEqual(estimate.raw_fill_ratio, 1.0, places=6)
        self.assertEqual(estimate.fill_level, FillLevel.HEAPED)

    def test_heap_only_outside_opening_counts(self):
        seg, conf = make_scene(heap=True)
        estimate = self._update(seg, conf)
        self.assertTrue(estimate.valid)
        self.assertAlmostEqual(estimate.material_ratio, 0.0, places=6)
        self.assertGreater(estimate.raw_fill_ratio, 0.0)


class TestGates(unittest.TestCase):
    def setUp(self):
        self.estimator = FillRatioEstimator()

    def _update(self, seg, conf, **kwargs):
        params = dict(
            opening_poly_px=OPENING,
            bucket_box_px=BUCKET_BOX,
            meters_per_px=METERS_PER_PX,
            bucket_depth_m=DEPTH,
        )
        params.update(kwargs)
        return self.estimator.update(seg, conf, **params)

    def test_dark_image_lens_dirty(self):
        seg, conf = make_scene()
        estimate = self._update(seg, conf, image_mean=2.0)
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.status, FillStatus.LENS_DIRTY)

    def test_flat_image_lens_dirty(self):
        seg, conf = make_scene()
        estimate = self._update(seg, conf, image_std=1.0)
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.status, FillStatus.LENS_DIRTY)

    def test_tiny_opening_occluded(self):
        seg, conf = make_scene()
        tiny = np.array([[30, 30], [34, 30], [34, 34], [30, 34]], dtype=np.float64)
        estimate = self._update(seg, conf, opening_poly_px=tiny)
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.status, FillStatus.OPENING_OCCLUDED)

    def test_missing_rim_occluded(self):
        seg, conf = make_scene(rim=False)
        estimate = self._update(seg, conf)
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.status, FillStatus.OPENING_OCCLUDED)

    def test_low_confidence(self):
        seg, conf = make_scene()
        estimate = self._update(seg, np.full_like(conf, 0.3))
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.status, FillStatus.LOW_CONFIDENCE)

    def test_projection_mismatch(self):
        seg, conf = make_scene()
        estimate = self._update(seg, conf, bucket_box_px=(0.0, 0.0, 4.0, 4.0))
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.status, FillStatus.PROJECTION_MISMATCH)
        self.assertLess(estimate.bucket_iou, 0.5)

    def test_missing_body_mismatch(self):
        seg, conf = make_scene(body=False, rim=False)
        estimate = self._update(seg, conf)
        self.assertFalse(estimate.valid)
        # 无斗沿先触发遮挡门控。
        self.assertEqual(estimate.status, FillStatus.OPENING_OCCLUDED)

    def test_shape_mismatch_raises(self):
        seg, conf = make_scene()
        with self.assertRaises(ValueError):
            self.estimator.update(
                seg, conf[:-1], OPENING, BUCKET_BOX, METERS_PER_PX, DEPTH
            )

    def test_invalid_scale_raises(self):
        seg, conf = make_scene()
        with self.assertRaises(ValueError):
            self._update(seg, conf, meters_per_px=0.0)

    def test_invalid_helper(self):
        estimate = self.estimator.invalid(FillStatus.FRAME_STALE)
        self.assertFalse(estimate.valid)
        self.assertEqual(estimate.fill_level, FillLevel.UNKNOWN)
        self.assertEqual(estimate.raw_fill_ratio, 0.0)


if __name__ == "__main__":
    unittest.main()
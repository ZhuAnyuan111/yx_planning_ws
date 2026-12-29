"""周期单调融合测试：单调性、跳变确认、无效保持、复位、时间回退。"""

import os
import sys
import unittest

sys.path.insert(
    0, os.path.join(os.path.dirname(__file__), "..", "src")
)

from bucket_fill_vision.cycle_fusion import CycleFusion, FusionConfig  # noqa: E402
from bucket_fill_vision.fill_ratio_estimator import (  # noqa: E402
    FillEstimate,
    FillLevel,
    FillStatus,                                
)

                                                                                                                                                                                                                    
                                                                                                                    
                                                                                                                                                                                  
def valid_estimate(ratio):
    return FillEstimate(
        raw_fill_ratio=ratio,
        fill_level=FillLevel.UNKNOWN,
        confidence=0.9,
        valid=True,
        status=FillStatus.OK,
    )


def invalid_estimate(status=FillStatus.OPENING_OCCLUDED):
    return FillEstimate(
        raw_fill_ratio=0.0,
        fill_level=FillLevel.UNKNOWN,
        confidence=0.0,
        valid=False,
        status=status,
    )


class TestCycleFusion(unittest.TestCase):
    def setUp(self):
        self.fusion = CycleFusion()

    def test_first_valid_frame_accepted(self):
        state = self.fusion.update(valid_estimate(0.3), 0.0)
        self.assertTrue(state.valid)
        self.assertTrue(state.ever_valid)
        self.assertAlmostEqual(state.fill_ratio, 0.3, places=6)
        self.assertEqual(state.fill_level, FillLevel.LOW)

    def test_monotonic_against_drop(self):
        self.fusion.update(valid_estimate(0.6), 0.0)
        state = self.fusion.update(valid_estimate(0.2), 0.1)
        self.assertAlmostEqual(state.fill_ratio, 0.6, places=6)
        self.assertEqual(state.fill_level, FillLevel.HALF)

    def test_invalid_holds_value_but_not_valid(self):
        self.fusion.update(valid_estimate(0.6), 0.0)
        state = self.fusion.update(invalid_estimate(), 0.1)
        self.assertFalse(state.valid)
        self.assertTrue(state.ever_valid)
        self.assertAlmostEqual(state.fill_ratio, 0.6, places=6)
        self.assertEqual(state.status, FillStatus.OPENING_OCCLUDED)

    def test_never_valid_stays_unknown(self):
        state = self.fusion.update(invalid_estimate(), 0.0)
        self.assertFalse(state.valid)
        self.assertFalse(state.ever_valid)
        self.assertEqual(state.fill_level, FillLevel.UNKNOWN)
        self.assertAlmostEqual(state.fill_ratio, 0.0, places=6)

    def test_large_jump_needs_confirmation(self):
        self.fusion.update(valid_estimate(0.1), 0.0)
        held = self.fusion.update(valid_estimate(0.8), 0.1)
        self.assertAlmostEqual(held.fill_ratio, 0.1, places=6)
        confirmed = self.fusion.update(valid_estimate(0.85), 0.2)
        self.assertAlmostEqual(confirmed.fill_ratio, 0.85, places=6)

    def test_unconfirmed_jump_discarded(self):
        self.fusion.update(valid_estimate(0.1), 0.0)
        self.fusion.update(valid_estimate(0.8), 0.1)
        state = self.fusion.update(valid_estimate(0.2), 0.2)
        self.assertAlmostEqual(state.fill_ratio, 0.2, places=6)

    def test_small_step_accepted_directly(self):
        self.fusion.update(valid_estimate(0.1), 0.0)
        state = self.fusion.update(valid_estimate(0.45), 0.1)
        self.assertAlmostEqual(state.fill_ratio, 0.45, places=6)

    def test_reset_clears_cycle(self):
        self.fusion.update(valid_estimate(0.9), 0.0)
        self.fusion.reset()
        state = self.fusion.update(valid_estimate(0.05), 1.0)
        self.assertAlmostEqual(state.fill_ratio, 0.05, places=6)
        self.assertEqual(state.fill_level, FillLevel.EMPTY)

    def test_fill_rate(self):
        self.fusion.update(valid_estimate(0.0), 0.0)
        state = self.fusion.update(valid_estimate(0.3), 0.5)
        self.assertAlmostEqual(state.fill_rate_per_s, 0.6, places=6)

    def test_time_backward_resets(self):
        self.fusion.update(valid_estimate(0.9), 5.0)
        state = self.fusion.update(valid_estimate(0.1), 4.0)
        self.assertAlmostEqual(state.fill_ratio, 0.1, places=6)

    def test_invalid_config_rejected(self):
        with self.assertRaises(ValueError):
            CycleFusion(FusionConfig(jump_threshold=0.0))
        with self.assertRaises(ValueError):
            CycleFusion(FusionConfig(jump_threshold=0.4, confirm_tolerance=0.4))


if __name__ == "__main__":
    unittest.main()
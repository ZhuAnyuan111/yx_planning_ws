"""几何投影模块单元测试：FK 对拍、投影、斗口朝向门控、退化输入。"""

import os
import sys
import unittest

import numpy as np

sys.path.insert(
    0, os.path.join(os.path.dirname(__file__), "..", "src")
)

from bucket_fill_vision.geometry import (  # noqa: E402
    BucketGeometry,
    BucketProjector,
    CameraModel,
    LinkGeometry,
    bucket_keypoints_upper,
    tooth_tip_base,
    tooth_tip_upper,
)

LINK = LinkGeometry()
BUCKET = BucketGeometry()
# 相机系：x_cam=上车y，y_cam=-上车z，z_cam=-上车x（朝 -x 前视）。
FRONT_ROTATION = (0.0, 1.0, 0.0, 0.0, 0.0, -1.0, -1.0, 0.0, 0.0)
FRONT_CAMERA = CameraModel(
    fx=500.0, fy=500.0, cx=320.0, cy=180.0, rotation=FRONT_ROTATION
)


class TestForwardKinematics(unittest.TestCase):
    def test_zero_angles_matches_link_sum(self):
        tooth = tooth_tip_upper(LINK, 0.0, 0.0, 0.0)
        radial = LINK.boom_pivot_x + LINK.boom_length + LINK.arm_length + LINK.bucket_tooth_length
        np.testing.assert_allclose(tooth, [-radial, LINK.boom_pivot_y, 0.0], atol=1e-9)

    def test_attitude_angle_chain(self):
        tooth = tooth_tip_upper(LINK, 10.0, -20.0, -30.0)
        boom, arm, phi = np.deg2rad([10.0, -10.0, -40.0])
        radial = (
            LINK.boom_pivot_x
            + LINK.boom_length * np.cos(boom)
            + LINK.arm_length * np.cos(arm)
            + LINK.bucket_tooth_length * np.cos(phi)
        )
        height = (
            LINK.boom_length * np.sin(boom)
            + LINK.arm_length * np.sin(arm)
            + LINK.bucket_tooth_length * np.sin(phi)
        )
        np.testing.assert_allclose(tooth, [-radial, LINK.boom_pivot_y, height], atol=1e-9)

    def test_base_frame_swing_180_points_forward(self):
        base = tooth_tip_base(LINK, 0.0, 0.0, 0.0, 180.0)
        radial = LINK.boom_pivot_x + LINK.boom_length + LINK.arm_length + LINK.bucket_tooth_length
        np.testing.assert_allclose(base, [radial, LINK.boom_pivot_y, 0.0], atol=1e-9)

    def test_base_frame_swing_zero_matches_upper(self):
        base = tooth_tip_base(LINK, 12.0, -45.0, -20.0, 0.0)
        upper = tooth_tip_upper(LINK, 12.0, -45.0, -20.0)
        np.testing.assert_allclose(base, upper, atol=1e-9)

    def test_hinge_tooth_distance_is_bucket_length(self):
        points = bucket_keypoints_upper(LINK, BUCKET, 15.0, -60.0, -40.0)
        distance = np.linalg.norm(points["tooth"] - points["hinge"])
        self.assertAlmostEqual(distance, LINK.bucket_tooth_length, places=9)

    def test_opening_normal_unit_and_points_away_from_interior(self):
        points = bucket_keypoints_upper(LINK, BUCKET, 0.0, -150.0, -35.0)
        normal = points["opening_normal"]
        self.assertAlmostEqual(float(np.linalg.norm(normal)), 1.0, places=9)
        toward_mouth = points["mouth_center"] - points["interior"]
        self.assertGreater(float(np.dot(normal, toward_mouth)), 0.0)


class TestProjection(unittest.TestCase):
    def setUp(self):
        self.projector = BucketProjector(LINK, BUCKET, FRONT_CAMERA)

    def test_unconfigured_camera_rejected(self):
        with self.assertRaises(ValueError):
            BucketProjector(LINK, BUCKET, CameraModel())

    def test_zero_pose_projects_near_image_center(self):
        result = self.projector.project(0.0, 0.0, 0.0)
        self.assertTrue(result.ok)
        tooth = result.keypoints_px["tooth"]
        radial = (
            LINK.boom_pivot_x + LINK.boom_length + LINK.arm_length + LINK.bucket_tooth_length
        )
        # y_cam = 0.03 -> 像素略偏右；z_cam = radial -> 深度为正。
        self.assertAlmostEqual(float(tooth[0]), 320.0 + 500.0 * 0.03 / radial, places=6)
        self.assertAlmostEqual(float(tooth[1]), 180.0, places=6)

    def test_roi_contains_all_keypoints_with_margin(self):
        result = self.projector.project(20.0, -70.0, -50.0)
        self.assertTrue(result.ok)
        x0, y0, x1, y1 = result.roi
        for point in result.keypoints_px.values():
            self.assertGreaterEqual(point[0], x0)
            self.assertLessEqual(point[0], x1)
            self.assertGreaterEqual(point[1], y0)
            self.assertLessEqual(point[1], y1)
        self.assertGreater(result.opening_area_px, 0.0)
        self.assertGreater(result.meters_per_px, 0.0)

    def test_behind_camera_rejected(self):
        camera = CameraModel(
            fx=500.0, fy=500.0, cx=320.0, cy=180.0,
            rotation=FRONT_ROTATION, translation=(0.0, 0.0, -50.0),
        )
        projector = BucketProjector(LINK, BUCKET, camera)
        result = projector.project(0.0, 0.0, 0.0)
        self.assertFalse(result.ok)
        self.assertEqual(result.reason, "behind_camera")

    def test_nonfinite_joints_rejected(self):
        result = self.projector.project(float("nan"), 0.0, 0.0)
        self.assertFalse(result.ok)
        self.assertEqual(result.reason, "nonfinite_joints")

    def test_distortion_shifts_pixel(self):
        camera = CameraModel(
            fx=500.0, fy=500.0, cx=320.0, cy=180.0,
            rotation=FRONT_ROTATION, distortion=(-0.2, 0.05, 0.0, 0.0, 0.0),
        )
        projector = BucketProjector(LINK, BUCKET, camera)
        plain = self.projector.project(20.0, -70.0, -50.0)
        distorted = projector.project(20.0, -70.0, -50.0)
        self.assertTrue(plain.ok and distorted.ok)
        delta = np.linalg.norm(
            plain.keypoints_px["tooth"] - distorted.keypoints_px["tooth"]
        )
        self.assertGreater(float(delta), 0.1)


class TestOpeningVisibility(unittest.TestCase):
    def _projector_with_camera_at(self, position, target):
        # 构造朝向 target 的相机（+z_cam 指向目标），保证铲斗在相机前方。
        position = np.asarray(position, dtype=np.float64)
        z_axis = np.asarray(target, dtype=np.float64) - position
        z_axis = z_axis / np.linalg.norm(z_axis)
        up = np.array([0.0, 0.0, 1.0])
        if abs(float(np.dot(up, z_axis))) > 0.9:
            up = np.array([1.0, 0.0, 0.0])
        x_axis = np.cross(up, z_axis)
        x_axis = x_axis / np.linalg.norm(x_axis)
        y_axis = np.cross(z_axis, x_axis)
        rotation = np.stack([x_axis, y_axis, z_axis], axis=0)
        translation = -rotation @ position
        camera = CameraModel(
            fx=500.0, fy=500.0, cx=320.0, cy=180.0,
            rotation=tuple(rotation.flatten()),
            translation=tuple(translation),
        )
        return BucketProjector(LINK, BUCKET, camera, max_opening_angle_deg=60.0)

    def test_camera_along_normal_sees_opening(self):
        points = bucket_keypoints_upper(LINK, BUCKET, 0.0, -150.0, -35.0)
        position = points["mouth_center"] + 4.0 * points["opening_normal"]
        result = self._projector_with_camera_at(
            position, points["mouth_center"]
        ).project(0.0, -150.0, -35.0)
        self.assertTrue(result.ok)
        self.assertTrue(result.opening_visible)
        self.assertLess(result.opening_angle_deg, 5.0)

    def test_camera_opposite_normal_sees_bucket_back(self):
        points = bucket_keypoints_upper(LINK, BUCKET, 0.0, -150.0, -35.0)
        position = points["mouth_center"] - 4.0 * points["opening_normal"]
        result = self._projector_with_camera_at(
            position, points["mouth_center"]
        ).project(0.0, -150.0, -35.0)
        self.assertTrue(result.ok)
        self.assertFalse(result.opening_visible)
        self.assertEqual(result.reason, "opening_back_facing")
        self.assertGreater(result.opening_angle_deg, 170.0)

    def test_grazing_angle_beyond_gate(self):
        points = bucket_keypoints_upper(LINK, BUCKET, 0.0, -150.0, -35.0)
        normal = points["opening_normal"]
        side = np.cross(normal, np.array([0.0, 1.0, 0.0]))
        side = side / np.linalg.norm(side)
        direction = np.cos(np.deg2rad(80.0)) * normal + np.sin(np.deg2rad(80.0)) * side
        position = points["mouth_center"] + 4.0 * direction
        result = self._projector_with_camera_at(
            position, points["mouth_center"]
        ).project(0.0, -150.0, -35.0)
        self.assertTrue(result.ok)
        self.assertFalse(result.opening_visible)
        self.assertAlmostEqual(result.opening_angle_deg, 80.0, places=3)


if __name__ == "__main__":
    unittest.main()
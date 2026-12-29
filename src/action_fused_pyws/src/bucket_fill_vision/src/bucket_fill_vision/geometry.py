"""FK-guided bucket projection for the swing-mounted front camera.

坐标约定（与 kinematics::swing_center_forward 逐式对齐）：
- 上车系取 swing=0：臂架指向 -x，z 向上；相机随回转转动，故投影不需要 swing 角。
- 外参把上车系点映射到相机系：p_cam = R @ p_up + t；相机沿 +z_cam 观察。
- 像素 = K * p_cam / z_cam，可选 plumb_bob 畸变 (k1, k2, p1, p2, k3)。

铲斗刚体模型（参数均需一次性实测，默认值只是占位）：
- 铰接点 Q = 齿尖 V - bucket_tooth_length * u，u 为齿尖方向（绝对姿态角 phi）。
- 斗口后沿中心 = Q + rear_along*u + rear_perp*n，n = rot90(u)。
- 斗内参考点 = Q + interior_along*u + interior_perp*n。
- 斗口法向 = 由斗内参考点指向斗口中心（物理上斗口背向斗内）。

仅依赖 numpy，便于无 ROS/OpenCV 环境下单元测试。
"""

from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class LinkGeometry:
    """与 kinematics 包 LinkGeometry 同源（单位 m）。"""

    boom_pivot_x: float = 0.09
    boom_pivot_y: float = 0.03
    boom_pivot_z: float = 0.0
    boom_length: float = 7.404
    arm_length: float = 2.613
    bucket_tooth_length: float = 2.194


@dataclass(frozen=True)
class BucketGeometry:
    """铲斗刚体尺寸，占位默认值，部署前必须实测覆盖。"""

    width: float = 1.2
    rear_along: float = -0.15
    rear_perp: float = 0.75
    interior_along: float = 0.9
    interior_perp: float = 0.25
    depth: float = 0.9
    roi_margin_ratio: float = 0.25


@dataclass(frozen=True)
class CameraModel:
    fx: float = 0.0
    fy: float = 0.0
    cx: float = 0.0
    cy: float = 0.0
    # 上车系 -> 相机系，行主序 9 元素；全 0 表示未标定。
    rotation: Tuple[float, ...] = (0.0,) * 9
    translation: Tuple[float, ...] = (0.0, 0.0, 0.0)
    distortion: Tuple[float, ...] = (0.0, 0.0, 0.0, 0.0, 0.0)

    def configured(self) -> bool:
        return self.fx > 0.0 and self.fy > 0.0 and any(
            abs(value) > 1.0e-12 for value in self.rotation
        )


@dataclass
class ProjectionResult:
    ok: bool = False
    reason: str = ""
    opening_visible: bool = False
    opening_angle_deg: float = 180.0
    # (x0, y0, x1, y1) 浮点像素，未裁剪到图像边界。
    roi: Tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    # 斗口四边形像素，顺序：齿尖左/齿尖右/后沿右/后沿左。
    opening_poly: Optional[np.ndarray] = None
    opening_area_px: float = 0.0
    meters_per_px: float = 0.0
    keypoints_px: Optional[Dict[str, np.ndarray]] = None
    tooth_upper: Optional[np.ndarray] = None


def tooth_tip_upper(
    link: LinkGeometry, boom_deg: float, arm_deg: float, bucket_deg: float
) -> np.ndarray:
    """swing=0 上车系齿尖位置，复刻 swing_center_forward 的平面链。"""
    boom = np.deg2rad(boom_deg)
    arm = np.deg2rad(boom_deg + arm_deg)
    bucket = np.deg2rad(boom_deg + arm_deg + bucket_deg)
    radial = (
        link.boom_pivot_x
        + link.boom_length * np.cos(boom)
        + link.arm_length * np.cos(arm)
        + link.bucket_tooth_length * np.cos(bucket)
    )
    height = (
        link.boom_pivot_z
        + link.boom_length * np.sin(boom)
        + link.arm_length * np.sin(arm)
        + link.bucket_tooth_length * np.sin(bucket)
    )
    return np.array([-radial, link.boom_pivot_y, height], dtype=np.float64)


def tooth_tip_base(
    link: LinkGeometry,
    boom_deg: float,
    arm_deg: float,
    bucket_deg: float,
    swing_deg: float,
) -> np.ndarray:
    """base 系齿尖位置（含回转），用于与 /RealBktPosXYZ 交叉校验。"""
    upper = tooth_tip_upper(link, boom_deg, arm_deg, bucket_deg)
    radial = -upper[0]
    direction = np.deg2rad(swing_deg) - np.pi
    return np.array(
        [
            np.cos(direction) * radial,
            np.sin(direction) * radial + link.boom_pivot_y,
            upper[2],
        ],
        dtype=np.float64,
    )


def bucket_keypoints_upper(
    link: LinkGeometry,
    bucket: BucketGeometry,
    boom_deg: float,
    arm_deg: float,
    bucket_deg: float,
) -> Dict[str, np.ndarray]:
    """铲斗刚体关键点与斗口法向（上车系，swing=0）。"""
    phi = np.deg2rad(boom_deg + arm_deg + bucket_deg)
    # (radial, z) 平面方向；radial+ 对应上车系 -x。
    u = np.array([np.cos(phi), np.sin(phi)], dtype=np.float64)
    n = np.array([-np.sin(phi), np.cos(phi)], dtype=np.float64)

    def to_upper(radial: float, height: float, lateral: float = 0.0) -> np.ndarray:
        return np.array([-radial, link.boom_pivot_y + lateral, height])

    tooth = tooth_tip_upper(link, boom_deg, arm_deg, bucket_deg)
    tooth_r, tooth_z = -tooth[0], tooth[2]
    hinge_r = tooth_r - link.bucket_tooth_length * u[0]
    hinge_z = tooth_z - link.bucket_tooth_length * u[1]
    rear_r = hinge_r + bucket.rear_along * u[0] + bucket.rear_perp * n[0]
    rear_z = hinge_z + bucket.rear_along * u[1] + bucket.rear_perp * n[1]
    interior_r = hinge_r + bucket.interior_along * u[0] + bucket.interior_perp * n[0]
    interior_z = hinge_z + bucket.interior_along * u[1] + bucket.interior_perp * n[1]

    half = bucket.width / 2.0
    mouth_center_r = (tooth_r + rear_r) / 2.0
    mouth_center_z = (tooth_z + rear_z) / 2.0
    normal2 = np.array([mouth_center_r - interior_r, mouth_center_z - interior_z])
    norm = float(np.linalg.norm(normal2))
    if norm < 1.0e-9:
        raise ValueError("degenerate bucket geometry: mouth center equals interior")
    normal2 = normal2 / norm
    normal3 = np.array([-normal2[0], 0.0, normal2[1]], dtype=np.float64)

    return {
        "hinge": to_upper(hinge_r, hinge_z),
        "tooth": tooth,
        "tooth_left": to_upper(tooth_r, tooth_z, -half),
        "tooth_right": to_upper(tooth_r, tooth_z, half),
        "rear_left": to_upper(rear_r, rear_z, -half),
        "rear_right": to_upper(rear_r, rear_z, half),
        "mouth_center": to_upper(mouth_center_r, mouth_center_z),
        "interior": to_upper(interior_r, interior_z),
        "opening_normal": normal3,
    }


def _polygon_area(poly: np.ndarray) -> float:
    x = poly[:, 0]
    y = poly[:, 1]
    return float(abs(np.dot(x, np.roll(y, -1)) - np.dot(y, np.roll(x, -1))) / 2.0)


class BucketProjector:
    """关节角 -> 图像 ROI / 斗口四边形 / 朝向门控。"""

    def __init__(
        self,
        link: LinkGeometry,
        bucket: BucketGeometry,
        camera: CameraModel,
        max_opening_angle_deg: float = 60.0,
        min_depth_m: float = 0.3,
    ):
        if not camera.configured():
            raise ValueError("camera model is not calibrated")
        if not 0.0 < max_opening_angle_deg < 180.0:
            raise ValueError("max_opening_angle_deg must be in (0, 180)")
        if min_depth_m <= 0.0:
            raise ValueError("min_depth_m must be positive")
        self.link = link
        self.bucket = bucket
        self.camera = camera
        self.max_opening_angle_deg = float(max_opening_angle_deg)
        self.min_depth_m = float(min_depth_m)
        self._rotation = np.asarray(camera.rotation, dtype=np.float64).reshape(3, 3)
        self._translation = np.asarray(camera.translation, dtype=np.float64)
        self._distortion = np.asarray(camera.distortion, dtype=np.float64)
        self._camera_center = self._rotation.T @ (-self._translation)

    def project(
        self, boom_deg: float, arm_deg: float, bucket_deg: float
    ) -> ProjectionResult:
        result = ProjectionResult()
        if not all(np.isfinite([boom_deg, arm_deg, bucket_deg])):
            result.reason = "nonfinite_joints"
            return result
        points = bucket_keypoints_upper(
            self.link, self.bucket, boom_deg, arm_deg, bucket_deg
        )
        result.tooth_upper = points["tooth"]
        names = ["hinge", "tooth", "tooth_left", "tooth_right", "rear_left", "rear_right"]
        cam_points = {}
        for name in names:
            cam_points[name] = self._rotation @ points[name] + self._translation
        depths = np.array([point[2] for point in cam_points.values()])
        if np.any(depths < self.min_depth_m):
            result.reason = "behind_camera"
            return result

        pixels = {name: self._to_pixel(point) for name, point in cam_points.items()}
        result.keypoints_px = pixels
        stack = np.stack([pixels[name] for name in names], axis=0)
        x0, y0 = stack.min(axis=0)
        x1, y1 = stack.max(axis=0)
        margin = self.bucket.roi_margin_ratio * max(x1 - x0, y1 - y0)
        result.roi = (float(x0 - margin), float(y0 - margin),
                      float(x1 + margin), float(y1 + margin))

        poly = np.stack(
            [pixels["tooth_left"], pixels["tooth_right"],
             pixels["rear_right"], pixels["rear_left"]],
            axis=0,
        )
        result.opening_poly = poly
        result.opening_area_px = _polygon_area(poly)

        mouth_cam = self._rotation @ points["mouth_center"] + self._translation
        result.meters_per_px = float(mouth_cam[2] / self.camera.fx)
        los = self._camera_center - points["mouth_center"]
        los_norm = float(np.linalg.norm(los))
        if los_norm < 1.0e-9:
            result.reason = "camera_at_mouth"
            return result
        cosine = float(np.dot(points["opening_normal"], los) / los_norm)
        angle = float(np.rad2deg(np.arccos(np.clip(cosine, -1.0, 1.0))))
        result.opening_angle_deg = angle
        result.opening_visible = angle <= self.max_opening_angle_deg
        result.ok = True
        if not result.opening_visible:
            result.reason = "opening_back_facing"
        return result

    def _to_pixel(self, cam_point: np.ndarray) -> np.ndarray:
        xn = cam_point[0] / cam_point[2]
        yn = cam_point[1] / cam_point[2]
        k1, k2, p1, p2, k3 = (list(self._distortion) + [0.0] * 5)[:5]
        r2 = xn * xn + yn * yn
        radial = 1.0 + k1 * r2 + k2 * r2 * r2 + k3 * r2 * r2 * r2
        xd = xn * radial + 2.0 * p1 * xn * yn + p2 * (r2 + 2.0 * xn * xn)
        yd = yn * radial + p1 * (r2 + 2.0 * yn * yn) + 2.0 * p2 * xn * yn
        return np.array(
            [self.camera.fx * xd + self.camera.cx,
             self.camera.fy * yd + self.camera.cy],
            dtype=np.float64,
        )
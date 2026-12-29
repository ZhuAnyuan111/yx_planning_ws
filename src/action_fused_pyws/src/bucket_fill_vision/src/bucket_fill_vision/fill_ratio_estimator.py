"""前视相机分割掩码 + FK 投影 -> 单帧相对充满度与档位。

分割类别：0=背景，1=斗体，2=物料（斗内+斗沿上料堆），3=斗沿。
本模块只做单帧计算与健康门控，不做时序滤波；周期单调融合见 cycle_fusion。
仅依赖 numpy，便于无 ROS/OpenCV 环境下单元测试。
"""

from dataclasses import dataclass
from enum import IntEnum
from typing import Sequence, Tuple

import numpy as np


class FillStatus(IntEnum):
    OK = 0
    FRAME_STALE = 1
    LOW_CONFIDENCE = 2
    OPENING_OCCLUDED = 3
    LENS_DIRTY = 4
    MODEL_ERROR = 5
    NO_EMPTY_REFERENCE = 6  # 保留兼容旧协议，前视方案不再使用
    NO_VALID_VIEW = 7
    PROJECTION_MISMATCH = 8
    JOINTS_STALE = 9


class FillLevel(IntEnum):
    UNKNOWN = 0
    EMPTY = 1
    LOW = 2
    HALF = 3
    FULL = 4
    HEAPED = 5


def level_of(ratio: float, thresholds: Sequence[float]) -> FillLevel:
    """thresholds = (空上限, 少上限, 半上限, 满上限)，超出为冒尖。"""
    if ratio < thresholds[0]:
        return FillLevel.EMPTY
    if ratio < thresholds[1]:
        return FillLevel.LOW
    if ratio < thresholds[2]:
        return FillLevel.HALF
    if ratio < thresholds[3]:
        return FillLevel.FULL
    return FillLevel.HEAPED


@dataclass(frozen=True)
class EstimatorConfig:
    min_confidence: float = 0.65
    # 斗沿像素占裁剪图比例下限，低于视为斗口不可见。
    min_rim_ratio: float = 0.01
    min_opening_area_px: float = 120.0
    min_bucket_iou: float = 0.5
    min_image_std: float = 5.0
    min_image_mean: float = 8.0
    max_image_mean: float = 247.0
    material_weight: float = 0.9
    heap_weight: float = 0.5
    level_thresholds: Tuple[float, float, float, float] = (0.15, 0.40, 0.70, 0.95)


@dataclass(frozen=True)
class FillEstimate:
    raw_fill_ratio: float
    fill_level: FillLevel
    confidence: float
    valid: bool
    status: FillStatus
    material_ratio: float = 0.0
    heap_norm: float = 0.0
    opening_area_px: float = 0.0
    bucket_iou: float = 0.0


def polygon_mask(poly: np.ndarray, height: int, width: int) -> np.ndarray:
    """偶奇规则多边形栅格化（像素中心采样），纯 numpy。"""
    poly = np.asarray(poly, dtype=np.float64)
    xs = np.arange(width, dtype=np.float64) + 0.5
    ys = np.arange(height, dtype=np.float64) + 0.5
    px, py = np.meshgrid(xs, ys)
    inside = np.zeros((height, width), dtype=bool)
    count = len(poly)
    for i in range(count):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % count]
        crosses = (y1 > py) != (y2 > py)
        with np.errstate(divide="ignore", invalid="ignore"):
            x_intersect = (x2 - x1) * (py - y1) / (y2 - y1) + x1
        inside ^= crosses & (px < x_intersect)
    return inside


def _box_iou(box_a: Tuple[float, float, float, float],
             box_b: Tuple[float, float, float, float]) -> float:
    ax0, ay0, ax1, ay1 = box_a
    bx0, by0, bx1, by1 = box_b
    ix0, iy0 = max(ax0, bx0), max(ay0, by0)
    ix1, iy1 = min(ax1, bx1), min(ay1, by1)
    inter = max(0.0, ix1 - ix0) * max(0.0, iy1 - iy0)
    area_a = max(0.0, ax1 - ax0) * max(0.0, ay1 - ay0)
    area_b = max(0.0, bx1 - bx0) * max(0.0, by1 - by0)
    union = area_a + area_b - inter
    return float(inter / union) if union > 0.0 else 0.0


class FillRatioEstimator:
    """单帧充满度估计：五重门控 + 斗口物料占比 + 斗沿上料堆高度。"""

    BACKGROUND = 0
    BUCKET_BODY = 1
    MATERIAL = 2
    BUCKET_RIM = 3

    def __init__(self, config: EstimatorConfig = EstimatorConfig()):
        if len(config.level_thresholds) != 4:
            raise ValueError("level_thresholds must contain four values")
        if not all(
            a < b for a, b in zip(config.level_thresholds, config.level_thresholds[1:])
        ):
            raise ValueError("level_thresholds must be strictly increasing")
        self.config = config

    def invalid(self, status: FillStatus, confidence: float = 0.0) -> FillEstimate:
        return FillEstimate(
            raw_fill_ratio=0.0,
            fill_level=FillLevel.UNKNOWN,
            confidence=float(np.clip(confidence, 0.0, 1.0)),
            valid=False,
            status=status,
        )

    def update(
        self,
        segmentation: np.ndarray,
        confidence_map: np.ndarray,
        opening_poly_px: np.ndarray,
        bucket_box_px: Tuple[float, float, float, float],
        meters_per_px: float,
        bucket_depth_m: float,
        image_mean: float = 128.0,
        image_std: float = 50.0,
    ) -> FillEstimate:
        cfg = self.config
        segmentation = np.asarray(segmentation)
        confidence_map = np.asarray(confidence_map)
        if segmentation.ndim != 2 or segmentation.shape != confidence_map.shape:
            raise ValueError("segmentation/confidence must be matching HxW arrays")
        height, width = segmentation.shape
        if height < 2 or width < 2:
            raise ValueError("crop is too small")
        if bucket_depth_m <= 0.0 or meters_per_px <= 0.0:
            raise ValueError("bucket_depth_m and meters_per_px must be positive")
        opening_poly_px = np.asarray(opening_poly_px, dtype=np.float64)
        if opening_poly_px.shape != (4, 2):
            raise ValueError("opening_poly_px must be 4x2")

        confidence = float(np.mean(np.clip(confidence_map, 0.0, 1.0)))

        # 门控 1：图像质量（过暗/过亮/无纹理 -> 镜头污损或致盲）。
        if (
            image_std < cfg.min_image_std
            or image_mean < cfg.min_image_mean
            or image_mean > cfg.max_image_mean
        ):
            return self.invalid(FillStatus.LENS_DIRTY, confidence)

        opening = polygon_mask(opening_poly_px, height, width)
        opening_area = float(np.count_nonzero(opening))
        # 门控 2：斗口投影面积过小（太远/太侧）。
        if opening_area < cfg.min_opening_area_px:
            return self.invalid(FillStatus.OPENING_OCCLUDED, confidence)

        rim_ratio = float(np.count_nonzero(segmentation == self.BUCKET_RIM)) / float(
            segmentation.size
        )
        # 门控 3：斗沿不可见。
        if rim_ratio < cfg.min_rim_ratio:
            return self.invalid(FillStatus.OPENING_OCCLUDED, confidence)

        # 门控 4：分割置信度。
        if confidence < cfg.min_confidence:
            return self.invalid(FillStatus.LOW_CONFIDENCE, confidence)

        # 门控 5：分割斗体与投影框 IoU（几何一致性交叉校验）。
        body = (segmentation == self.BUCKET_BODY) | (segmentation == self.BUCKET_RIM)
        iou = 0.0
        if np.any(body):
            rows = np.any(body, axis=1)
            cols = np.any(body, axis=0)
            y0, y1 = np.where(rows)[0][[0, -1]]
            x0, x1 = np.where(cols)[0][[0, -1]]
            iou = _box_iou(
                (float(x0), float(y0), float(x1 + 1), float(y1 + 1)), bucket_box_px
            )
        if iou < cfg.min_bucket_iou:
            return FillEstimate(
                raw_fill_ratio=0.0,
                fill_level=FillLevel.UNKNOWN,
                confidence=confidence,
                valid=False,
                status=FillStatus.PROJECTION_MISMATCH,
                opening_area_px=opening_area,
                bucket_iou=iou,
            )

        material = segmentation == self.MATERIAL
        material_inside = float(np.count_nonzero(material & opening))
        material_ratio = float(np.clip(material_inside / opening_area, 0.0, 1.0))

        # 料堆：斗口外、朝"背离斗体"方向凸出的物料，高度按尺度归一化到斗深。
        heap_norm = 0.0
        ys, xs = np.nonzero(opening)
        opening_centroid = np.array([xs.mean(), ys.mean()])
        body_ys, body_xs = np.nonzero(segmentation == self.BUCKET_BODY)
        if body_xs.size > 0:
            body_centroid = np.array([body_xs.mean(), body_ys.mean()])
            up = opening_centroid - body_centroid
            up_norm = float(np.linalg.norm(up))
            if up_norm > 1.0e-6:
                up = up / up_norm
                heap = material & ~opening
                hy, hx = np.nonzero(heap)
                if hx.size > 0:
                    offsets = (hx - opening_centroid[0]) * up[0] + (
                        hy - opening_centroid[1]
                    ) * up[1]
                    positive = offsets[offsets > 0.0]
                    if positive.size > 0:
                        heap_height_px = float(positive.max())
                        heap_norm = float(
                            np.clip(heap_height_px * meters_per_px / bucket_depth_m,
                                    0.0, 1.0)
                        )

        raw = float(
            np.clip(cfg.material_weight * material_ratio + cfg.heap_weight * heap_norm,
                    0.0, 1.0)
        )
        return FillEstimate(
            raw_fill_ratio=raw,
            fill_level=level_of(raw, cfg.level_thresholds),
            confidence=confidence,
            valid=True,
            status=FillStatus.OK,
            material_ratio=material_ratio,
            heap_norm=heap_norm,
            opening_area_px=opening_area,
            bucket_iou=iou,
        )
"""挖掘周期内充满度单调融合。

挖掘过程中斗内物料只增不减：
- 只用有效帧更新，周期内取单调最大值；
- 单帧大跳变需下一有效帧确认，防止分割抽风直接拉满；
- 无效帧保留已有估计，但 valid=False，消费端不得当作新测量；
- 整个周期从未有效 -> 输出 UNKNOWN，不冒充空斗；
- 阶段进入/退出挖掘时由节点调用 reset()。
"""

from dataclasses import dataclass
from typing import Optional, Tuple

from .fill_ratio_estimator import (
    FillEstimate,
    FillLevel,
    FillStatus,
    level_of,
)


@dataclass(frozen=True)
class FusionConfig:
    jump_threshold: float = 0.4
    confirm_tolerance: float = 0.1
    level_thresholds: Tuple[float, float, float, float] = (0.15, 0.40, 0.70, 0.95)


@dataclass(frozen=True)
class FusedState:
    fill_ratio: float
    fill_level: FillLevel
    valid: bool
    status: FillStatus
    ever_valid: bool
    raw_fill_ratio: float
    fill_rate_per_s: float = 0.0


class CycleFusion:
    def __init__(self, config: FusionConfig = FusionConfig()):
        if config.jump_threshold <= 0.0:
            raise ValueError("jump_threshold must be positive")
        if not 0.0 <= config.confirm_tolerance < config.jump_threshold:
            raise ValueError("confirm_tolerance must be in [0, jump_threshold)")
        self.config = config
        self.reset()

    def reset(self) -> None:
        self._ratio = 0.0
        self._ever_valid = False
        self._pending: Optional[float] = None
        self._last_stamp: Optional[float] = None

    def update(self, estimate: FillEstimate, stamp_sec: float) -> FusedState:
        if self._last_stamp is not None and stamp_sec < self._last_stamp:
            # 时间回退（回放/系统时间跳变）：丢弃周期状态重新开始。
            self.reset()
        if not estimate.valid:
            status = estimate.status
            if status == FillStatus.OK:
                status = FillStatus.NO_VALID_VIEW
            return FusedState(
                fill_ratio=self._ratio,
                fill_level=level_of(self._ratio, self.config.level_thresholds)
                if self._ever_valid
                else FillLevel.UNKNOWN,
                valid=False,
                status=status,
                ever_valid=self._ever_valid,
                raw_fill_ratio=estimate.raw_fill_ratio,
            )

        candidate = float(estimate.raw_fill_ratio)
        previous = self._ratio
        if self._ever_valid and candidate > previous + self.config.jump_threshold:
            if (
                self._pending is not None
                and candidate >= self._pending - self.config.confirm_tolerance
            ):
                accepted = candidate
                self._pending = None
            else:
                self._pending = candidate
                accepted = previous
        else:
            accepted = max(previous, candidate)
            self._pending = None

        rate = 0.0
        if self._last_stamp is not None and self._ever_valid:
            dt = stamp_sec - self._last_stamp
            if dt > 1.0e-6:
                rate = (accepted - previous) / dt
        self._ratio = accepted
        self._ever_valid = True
        self._last_stamp = stamp_sec
        return FusedState(
            fill_ratio=self._ratio,
            fill_level=level_of(self._ratio, self.config.level_thresholds),
            valid=True,
            status=FillStatus.OK,
            ever_valid=True,
            raw_fill_ratio=candidate,
            fill_rate_per_s=float(rate),
        )
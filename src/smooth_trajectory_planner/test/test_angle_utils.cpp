/// @file test_angle_utils.cpp
/// @brief smooth angle_utils 工具函数离线单元测试（纯 C++，无 ROS 运行时依赖）。
///
/// 覆盖：Deg2Rad/Rad2Deg、NormalizeAngle、SignedShortestDiffDeg、
///       ShortestAngularDistanceDeg、ComputeTruckHeadingBetaDeg（与 dump 一致：
///       近点→远点连线优先 + RTK β=(360−α) 回退）。

#include <gtest/gtest.h>

#include <cmath>

#include "smooth_trajectory_planner/angle_utils.h"

using namespace smooth_trajectory_planner;

// ==================== Deg2Rad / Rad2Deg ====================

TEST(AngleUtils, DegRadRoundTrip) {
  for (double d : {0.0, 45.0, 90.0, 180.0, -90.0, 360.0, 720.0}) {
    EXPECT_NEAR(d, Rad2Deg(Deg2Rad(d)), 1e-12);
  }
}

TEST(AngleUtils, Deg2RadKnown) {
  EXPECT_NEAR(Deg2Rad(180.0), kPi, 1e-12);
  EXPECT_NEAR(Deg2Rad(90.0), kPi / 2.0, 1e-12);
  EXPECT_NEAR(Deg2Rad(-180.0), -kPi, 1e-12);
}

// ==================== NormalizeAngle（归一到 [0,360)）====================

TEST(AngleUtils, Normalize_Normal) {
  EXPECT_NEAR(NormalizeAngle(45.0), 45.0, 1e-12);
}

TEST(AngleUtils, Normalize_Zero) {
  EXPECT_NEAR(NormalizeAngle(0.0), 0.0, 1e-12);
}

TEST(AngleUtils, Normalize_Negative) {
  EXPECT_NEAR(NormalizeAngle(-10.0), 350.0, 1e-12);
}

TEST(AngleUtils, Normalize_Over360) {
  EXPECT_NEAR(NormalizeAngle(370.0), 10.0, 1e-12);
}

TEST(AngleUtils, Normalize_Exactly360) {
  EXPECT_NEAR(NormalizeAngle(360.0), 0.0, 1e-12);
}

TEST(AngleUtils, Normalize_LargeNeg) {
  // -730 + 2*360 = -10 → 350
  EXPECT_NEAR(NormalizeAngle(-730.0), 350.0, 1e-12);
}

TEST(AngleUtils, Normalize_LargePos) {
  // 730 - 2*360 = 10
  EXPECT_NEAR(NormalizeAngle(730.0), 10.0, 1e-12);
}

TEST(AngleUtils, Normalize_AlwaysInRange) {
  for (double d : {-1000.0, -360.0, -0.5, 0.0, 0.5, 359.9, 360.0, 1234.5}) {
    const double r = NormalizeAngle(d);
    EXPECT_GE(r, 0.0);
    EXPECT_LT(r, 360.0);
  }
}

// ==================== ShortestAngularDistanceDeg（[0,180]）====================

TEST(AngleUtils, ShortestDist_SameAngle) {
  EXPECT_NEAR(ShortestAngularDistanceDeg(45.0, 45.0), 0.0, 1e-12);
}

TEST(AngleUtils, ShortestDist_Opposite) {
  EXPECT_NEAR(ShortestAngularDistanceDeg(0.0, 180.0), 180.0, 1e-12);
}

TEST(AngleUtils, ShortestDist_AcrossZero) {
  // 350° 与 10° 最短距离 20°（跨 0° 边界）
  EXPECT_NEAR(ShortestAngularDistanceDeg(350.0, 10.0), 20.0, 1e-12);
  EXPECT_NEAR(ShortestAngularDistanceDeg(10.0, 350.0), 20.0, 1e-12);
}

TEST(AngleUtils, ShortestDist_AlwaysNonNeg) {
  EXPECT_GE(ShortestAngularDistanceDeg(100.0, 200.0), 0.0);
  EXPECT_GE(ShortestAngularDistanceDeg(-30.0, 30.0), 0.0);
}

TEST(AngleUtils, ShortestDist_NegativeAngles) {
  EXPECT_NEAR(ShortestAngularDistanceDeg(-10.0, 10.0), 20.0, 1e-12);
}

TEST(AngleUtils, ShortestDist_MaxIs180) {
  EXPECT_NEAR(ShortestAngularDistanceDeg(10.0, 190.0), 180.0, 1e-12);
}

// ==================== SignedShortestDiffDeg（(-180,180]）====================

TEST(AngleUtils, SignedDiff_CW) {
  // 从 10° 到 350°：最短路径 -20°（顺时针）
  EXPECT_NEAR(SignedShortestDiffDeg(10.0, 350.0), -20.0, 1e-12);
}

TEST(AngleUtils, SignedDiff_CCW) {
  // 从 350° 到 10°：最短路径 +20°（逆时针）
  EXPECT_NEAR(SignedShortestDiffDeg(350.0, 10.0), 20.0, 1e-12);
}

TEST(AngleUtils, SignedDiff_SameAngle) {
  EXPECT_NEAR(SignedShortestDiffDeg(90.0, 90.0), 0.0, 1e-12);
}

TEST(AngleUtils, SignedDiff_180) {
  EXPECT_NEAR(std::abs(SignedShortestDiffDeg(0.0, 180.0)), 180.0, 1e-12);
}

TEST(AngleUtils, SignedDiff_InRange) {
  for (double a : {0.0, 90.0, 350.0, -45.0}) {
    for (double b : {0.0, 10.0, 200.0, 359.0, -100.0}) {
      const double d = SignedShortestDiffDeg(a, b);
      EXPECT_GT(d, -180.0 - 1e-12);
      EXPECT_LE(d, 180.0 + 1e-12);
    }
  }
}

// ==================== ComputeTruckHeadingBetaDeg ====================
// 卡车航向：优先近点→远点连线 atan2(Δy,Δx)，远点无效/重合回退 RTK β=(360−α)。

// ---- 连线方向：四象限轴向（from_line=true）----
TEST(TruckHeading, Line_AxisAligned_Quadrants) {
  bool from_line = false;
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 1, 0, true, 999, &from_line),
              0.0, 1e-9);
  EXPECT_TRUE(from_line);
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, 1, true, 999, &from_line),
              90.0, 1e-9);
  EXPECT_TRUE(from_line);
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, -1, 0, true, 999, &from_line),
              180.0, 1e-9);
  EXPECT_TRUE(from_line);
  // -y → atan2(-1,0)=-90 → 回包 270°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, -1, true, 999, &from_line),
              270.0, 1e-9);
  EXPECT_TRUE(from_line);
}

// ---- 连线方向：斜向与第三象限 ----
TEST(TruckHeading, Line_Diagonal) {
  // dx=3, dy=4 → atan2(4,3)=53.130102°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(2, 3, 5, 7, true, 0),
              53.13010235415598, 1e-6);
  // dx=-3, dy=-4 → -126.869898 → 回包 233.130102°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(-1, -1, -4, -5, true, 0),
              233.13010235415598, 1e-6);
}

// ---- 平移不变性 ----
TEST(TruckHeading, Line_TranslationInvariant) {
  const double b1 = ComputeTruckHeadingBetaDeg(0, 0, 3, 4, true, 0);
  const double b2 = ComputeTruckHeadingBetaDeg(10, 20, 13, 24, true, 0);
  EXPECT_NEAR(b1, b2, 1e-9);
}

// ---- 回退：远点无效 → RTK β=(360−α)，from_line=false（四方向）----
TEST(TruckHeading, Fallback_FarInvalid) {
  bool from_line = true;
  // α=60 → β=300（即使给出 far 坐标，far_valid=false 也回退）
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 5, 5, false, 60, &from_line),
              300.0, 1e-9);
  EXPECT_FALSE(from_line);
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, 0, false, 0), 0.0, 1e-9);
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, 0, false, 90), 270.0, 1e-9);
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, 0, false, 180), 180.0, 1e-9);
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, 0, false, 270), 90.0, 1e-9);
}

// ---- 回退：两点重合（far_valid=true 但连线长=0）----
TEST(TruckHeading, Fallback_Coincident) {
  bool from_line = true;
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(4, 8, 4, 8, true, 90, &from_line),
              270.0, 1e-9);
  EXPECT_FALSE(from_line);
}

// ---- 回退：连线长低于自定义 min_line_len ----
TEST(TruckHeading, Fallback_BelowMinLineLen) {
  bool from_line = true;
  // 连线长 0.5 < min_line_len=1.0 → 回退 RTK
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0.5, 0, true, 60,
                                         &from_line, 1.0),
              300.0, 1e-9);
  EXPECT_FALSE(from_line);
  // 连线长 1.5 > min_line_len=1.0 → 用连线 → 0°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 1.5, 0, true, 60,
                                         &from_line, 1.0),
              0.0, 1e-9);
  EXPECT_TRUE(from_line);
}

// ---- 一致性：远点沿 RTK 航向 forward=(cosβ,sinβ) 放置时两法相同 ----
TEST(TruckHeading, LineAndRtkConsistent) {
  const double alpha = 60.0;
  const double beta_rtk = NormalizeAngle(360.0 - alpha);  // =300°
  const double fx = std::cos(Deg2Rad(beta_rtk));
  const double fy = std::sin(Deg2Rad(beta_rtk));
  const double beta_line = ComputeTruckHeadingBetaDeg(0, 0, fx, fy, true, alpha);
  EXPECT_NEAR(beta_line, beta_rtk, 1e-6);
}

// ---- from_line 指针为空时不崩溃 ----
TEST(TruckHeading, NullFromLinePointer) {
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 1, 1, true, 0, nullptr),
              45.0, 1e-9);
}

// ---- 实测数据回归（与 dump 验证同一组）----
// truck_center_unloadpoint : (-8.752, 2.02)
// truck_center_unloadpoint2: (-9.25, 1.977)
// truck_center_point.w     : α=174.985
TEST(TruckHeading, RealMeasuredData) {
  const double nx = -8.752, ny = 2.02;
  const double fx = -9.25, fy = 1.977;
  const double alpha = 174.985;
  bool from_line = false;
  // 连线分支：β≈184.935°
  const double beta_line =
      ComputeTruckHeadingBetaDeg(nx, ny, fx, fy, true, alpha, &from_line);
  EXPECT_TRUE(from_line);
  EXPECT_NEAR(beta_line, 184.935, 1e-3);
  // RTK 回退：β=360−174.985=185.015°
  const double beta_rtk =
      ComputeTruckHeadingBetaDeg(nx, ny, fx, fy, false, alpha, &from_line);
  EXPECT_FALSE(from_line);
  EXPECT_NEAR(beta_rtk, 185.015, 1e-9);
  // 两源差≈0.08°（坐标三位小数精度内一致）
  double diff = std::fabs(beta_line - beta_rtk);
  if (diff > 180.0) diff = 360.0 - diff;
  EXPECT_NEAR(diff, 0.08, 1e-3);
}
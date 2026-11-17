/// @file test_angle_utils.cpp
/// @brief angle_utils 工具函数离线单元测试（纯 C++，无 ROS 运行时依赖）。

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "dump_trajectory_planner/angle_utils.h"

using namespace dump_trajectory_planner;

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

// ==================== NormalizeRadToPi ====================

TEST(AngleUtils, NormalizeRadToPi_Zero) {
  EXPECT_NEAR(NormalizeRadToPi(0.0), 0.0, 1e-12);
}

TEST(AngleUtils, NormalizeRadToPi_Pi) {
  // π 应归一化到 π（区间为 (-π, π]）
  EXPECT_NEAR(NormalizeRadToPi(kPi), kPi, 1e-12);
}

TEST(AngleUtils, NormalizeRadToPi_NegPi) {
  // -π 应归一化到 π（-π 不在开区间内，+2π 后为 π）
  EXPECT_NEAR(NormalizeRadToPi(-kPi), kPi, 1e-12);
}

TEST(AngleUtils, NormalizeRadToPi_TwoPi) {
  EXPECT_NEAR(NormalizeRadToPi(2.0 * kPi), 0.0, 1e-12);
}

TEST(AngleUtils, NormalizeRadToPi_LargeValues) {
  // 10π → 归一化到 (-π, π]
  double r = NormalizeRadToPi(10.0 * kPi);
  EXPECT_TRUE(r > -kPi - 1e-12 && r <= kPi + 1e-12);
  EXPECT_NEAR(r, 0.0, 1e-12);  // 10π = 5×2π → 0
}

TEST(AngleUtils, NormalizeRadToPi_NegativeLarge) {
  double r = NormalizeRadToPi(-7.0 * kPi);
  EXPECT_TRUE(r > -kPi - 1e-12 && r <= kPi + 1e-12);
  // -7π = -3×2π - π → -π → 归一化到 π
  EXPECT_NEAR(std::abs(r), kPi, 1e-12);
}

// ==================== ShortestAngularDistanceDeg ====================

TEST(AngleUtils, ShortestDist_SameAngle) {
  EXPECT_NEAR(ShortestAngularDistanceDeg(45.0, 45.0), 0.0, 1e-12);
}

TEST(AngleUtils, ShortestDist_Opposite) {
  EXPECT_NEAR(ShortestAngularDistanceDeg(0.0, 180.0), 180.0, 1e-12);
}

TEST(AngleUtils, ShortestDist_AcrossZero) {
  // 350° 与 10° 的最短距离应为 20°（跨 0° 边界）
  EXPECT_NEAR(ShortestAngularDistanceDeg(350.0, 10.0), 20.0, 1e-12);
}

TEST(AngleUtils, ShortestDist_AcrossZero2) {
  // 10° 与 350° 同理
  EXPECT_NEAR(ShortestAngularDistanceDeg(10.0, 350.0), 20.0, 1e-12);
}

TEST(AngleUtils, ShortestDist_AlwaysNonNeg) {
  EXPECT_GE(ShortestAngularDistanceDeg(100.0, 200.0), 0.0);
  EXPECT_GE(ShortestAngularDistanceDeg(-30.0, 30.0), 0.0);
}

TEST(AngleUtils, ShortestDist_NegativeAngles) {
  // -10° 与 10°：距离 20°
  EXPECT_NEAR(ShortestAngularDistanceDeg(-10.0, 10.0), 20.0, 1e-12);
}

// ==================== SignedShortestDiffDeg ====================

TEST(AngleUtils, SignedDiff_CW) {
  // 从 10° 到 350°：最短路径是 -20°（顺时针）
  EXPECT_NEAR(SignedShortestDiffDeg(10.0, 350.0), -20.0, 1e-12);
}

TEST(AngleUtils, SignedDiff_CCW) {
  // 从 350° 到 10°：最短路径是 +20°（逆时针）
  EXPECT_NEAR(SignedShortestDiffDeg(350.0, 10.0), 20.0, 1e-12);
}

TEST(AngleUtils, SignedDiff_SameAngle) {
  EXPECT_NEAR(SignedShortestDiffDeg(90.0, 90.0), 0.0, 1e-12);
}

TEST(AngleUtils, SignedDiff_180) {
  // 恰好 180°：约定返回 +180（或 -180，取决于实现，这里检查绝对值）
  EXPECT_NEAR(std::abs(SignedShortestDiffDeg(0.0, 180.0)), 180.0, 1e-12);
}

// ==================== WrapTo360Deg ====================

TEST(AngleUtils, WrapTo360_Normal) {
  EXPECT_NEAR(WrapTo360Deg(45.0), 45.0, 1e-12);
}

TEST(AngleUtils, WrapTo360_Negative) {
  EXPECT_NEAR(WrapTo360Deg(-10.0), 350.0, 1e-12);
}

TEST(AngleUtils, WrapTo360_Over360) {
  EXPECT_NEAR(WrapTo360Deg(370.0), 10.0, 1e-12);
}

TEST(AngleUtils, WrapTo360_Exactly360) {
  EXPECT_NEAR(WrapTo360Deg(360.0), 0.0, 1e-12);
}

TEST(AngleUtils, WrapTo360_Zero) {
  EXPECT_NEAR(WrapTo360Deg(0.0), 0.0, 1e-12);
}

TEST(AngleUtils, WrapTo360_LargeNeg) {
  EXPECT_NEAR(WrapTo360Deg(-730.0), 350.0, 1e-12);  // -730 + 2*360 = -10 → 350
}

// ==================== UnwrapSwingSequence ====================

TEST(AngleUtils, UnwrapSwing_Normal) {
  // 不跨边界：展开后不变
  std::vector<kinematics::JointState> wps(3);
  wps[0].swing = Deg2Rad(30.0);
  wps[1].swing = Deg2Rad(60.0);
  wps[2].swing = Deg2Rad(90.0);
  UnwrapSwingSequence(wps);
  EXPECT_NEAR(Rad2Deg(wps[1].swing), 60.0, 1e-10);
  EXPECT_NEAR(Rad2Deg(wps[2].swing), 90.0, 1e-10);
}

TEST(AngleUtils, UnwrapSwing_AcrossZero) {
  // 从 350° → 10°：展开后第二点应为 370°（即 350+20），而非 10°
  std::vector<kinematics::JointState> wps(2);
  wps[0].swing = Deg2Rad(350.0);
  wps[1].swing = Deg2Rad(10.0);
  UnwrapSwingSequence(wps);
  EXPECT_NEAR(Rad2Deg(wps[1].swing), 370.0, 1e-10);
}

TEST(AngleUtils, UnwrapSwing_Multiple) {
  // 连续跨越：300° → 30° → 60°
  std::vector<kinematics::JointState> wps(3);
  wps[0].swing = Deg2Rad(300.0);
  wps[1].swing = Deg2Rad(30.0);   // diff = +90° → 300+90=390
  wps[2].swing = Deg2Rad(60.0);   // diff from 390: 60-390=-330 → normalize=+30 → 420
  UnwrapSwingSequence(wps);
  EXPECT_NEAR(Rad2Deg(wps[1].swing), 390.0, 1e-10);
  EXPECT_NEAR(Rad2Deg(wps[2].swing), 420.0, 1e-10);
}

// ==================== MaxJointErrorDeg ====================

TEST(AngleUtils, MaxJointError_Zero) {
  kinematics::JointState a{Deg2Rad(45.0), Deg2Rad(30.0), Deg2Rad(-60.0), Deg2Rad(-90.0)};
  EXPECT_NEAR(MaxJointErrorDeg(a, a), 0.0, 1e-12);
}

TEST(AngleUtils, MaxJointError_SwingDominates) {
  kinematics::JointState a{Deg2Rad(10.0), 0.0, 0.0, 0.0};
  kinematics::JointState b{Deg2Rad(50.0), 0.0, 0.0, 0.0};
  EXPECT_NEAR(MaxJointErrorDeg(a, b), 40.0, 1e-10);
}

TEST(AngleUtils, MaxJointError_SwingWrap) {
  // swing 跨 0/360 时应用最短角距离：350° vs 10° = 20°
  kinematics::JointState a{Deg2Rad(350.0), 0.0, 0.0, 0.0};
  kinematics::JointState b{Deg2Rad(10.0), 0.0, 0.0, 0.0};
  EXPECT_NEAR(MaxJointErrorDeg(a, b), 20.0, 1e-10);
}

TEST(AngleUtils, MaxJointError_BoomDominates) {
  kinematics::JointState a{0.0, Deg2Rad(10.0), 0.0, 0.0};
  kinematics::JointState b{0.0, Deg2Rad(45.0), 0.0, 0.0};
  EXPECT_NEAR(MaxJointErrorDeg(a, b), 35.0, 1e-10);
}

// ==================== ComputeTruckHeadingBetaDeg ====================
// 卡车航向：优先近点→远点连线 atan2(Δy,Δx)，远点无效/重合回退 RTK β=(180−α)。

// ---- 连线方向：四象限轴向（from_line=true）----
TEST(TruckHeading, Line_AxisAligned_Quadrants) {
  bool from_line = false;
  // +x 方向 → 0°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 1, 0, true, 999, &from_line),
              0.0, 1e-9);
  EXPECT_TRUE(from_line);
  // +y 方向 → 90°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, 1, true, 999, &from_line),
              90.0, 1e-9);
  EXPECT_TRUE(from_line);
  // -x 方向 → 180°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, -1, 0, true, 999, &from_line),
              180.0, 1e-9);
  EXPECT_TRUE(from_line);
  // -y 方向 → atan2(-1,0)=-90 → 回包 270°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, -1, true, 999, &from_line),
              270.0, 1e-9);
  EXPECT_TRUE(from_line);
}

// ---- 连线方向：斜向与第三象限（验证 atan2 象限与回包）----
TEST(TruckHeading, Line_Diagonal) {
  // dx=3, dy=4 → atan2(4,3)=53.130102°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(2, 3, 5, 7, true, 0),
              53.13010235415598, 1e-6);
  // dx=-3, dy=-4 → atan2(-4,-3)=-126.869898 → 回包 233.130102°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(-1, -1, -4, -5, true, 0),
              233.13010235415598, 1e-6);
}

// ---- 平移不变性：相同方向向量在不同 base 位置→相同 β ----
TEST(TruckHeading, Line_TranslationInvariant) {
  const double b1 = ComputeTruckHeadingBetaDeg(0, 0, 3, 4, true, 0);
  const double b2 = ComputeTruckHeadingBetaDeg(10, 20, 13, 24, true, 0);
  EXPECT_NEAR(b1, b2, 1e-9);
}

// ---- 回退：远点无效 → RTK β=(180−α)，from_line=false ----
TEST(TruckHeading, Fallback_FarInvalid) {
  bool from_line = true;
  // α=60 → β=120（即使给出了 far 坐标，far_valid=false 也应回退）
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 5, 5, false, 60, &from_line),
              120.0, 1e-9);
  EXPECT_FALSE(from_line);
  // α=0 → 180；α=180 → 0；α=90 → 90
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, 0, false, 0), 180.0, 1e-9);
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, 0, false, 180), 0.0, 1e-9);
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, 0, false, 90), 90.0, 1e-9);
  // α=270 → 180−270=-90 → 回包 270
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0, 0, false, 270), 270.0, 1e-9);
}

// ---- 回退：两点重合（far_valid=true 但连线长=0）----
TEST(TruckHeading, Fallback_Coincident) {
  bool from_line = true;
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(4, 8, 4, 8, true, 90, &from_line),
              90.0, 1e-9);
  EXPECT_FALSE(from_line);
}

// ---- 回退：连线长低于自定义 min_line_len ----
TEST(TruckHeading, Fallback_BelowMinLineLen) {
  bool from_line = true;
  // 连线长 0.5 < min_line_len=1.0 → 回退 RTK
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 0.5, 0, true, 60,
                                         &from_line, 1.0),
              120.0, 1e-9);
  EXPECT_FALSE(from_line);
  // 连线长 1.5 > min_line_len=1.0 → 用连线 → 0°
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 1.5, 0, true, 60,
                                         &from_line, 1.0),
              0.0, 1e-9);
  EXPECT_TRUE(from_line);
}

// ---- 一致性：远点沿 RTK 航向的 forward=(cosβ,sinβ) 放置时，连线法与回退法结果相同 ----
TEST(TruckHeading, LineAndRtkConsistent) {
  const double alpha = 60.0;                 // RTK 方位角
  const double beta_rtk = WrapTo360Deg(180.0 - alpha);  // =120°
  // 沿 forward=(cosβ,sinβ) 放远点
  const double fx = std::cos(Deg2Rad(beta_rtk));
  const double fy = std::sin(Deg2Rad(beta_rtk));
  const double beta_line =
      ComputeTruckHeadingBetaDeg(0, 0, fx, fy, true, alpha);
  EXPECT_NEAR(beta_line, beta_rtk, 1e-6);
}

// ---- from_line 指针为空时不崩溃 ----
TEST(TruckHeading, NullFromLinePointer) {
  EXPECT_NEAR(ComputeTruckHeadingBetaDeg(0, 0, 1, 1, true, 0, nullptr),
              45.0, 1e-9);
}

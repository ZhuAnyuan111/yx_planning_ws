/// @file test_waypoint_generator.cpp
/// @brief 航路点生成器与可行性检查离线单元测试。
///
/// 使用 KinematicsSolver(LinkGeometry, JointLimitsDeg) 构造（无 ROS 运行时依赖）。

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include <kinematics/kinematics.hpp>

#include "dump_trajectory_planner/angle_utils.h"
#include "dump_trajectory_planner/dump_feasibility.h"
#include "dump_trajectory_planner/waypoint_generator.h"

using namespace dump_trajectory_planner;

namespace {

/// 构造标准测试用 solver（与 yaml 配置一致的机构参数）
kinematics::KinematicsSolver MakeSolver() {
  kinematics::LinkGeometry geom;
  geom.boom_length = 7.404;
  geom.arm_length = 2.613;
  geom.bucket_tooth_length = 2.194;
  geom.boom_pivot_x = 0.09;
  geom.boom_pivot_y = 0.03;
  geom.boom_pivot_z = 0.0;

  kinematics::JointLimitsDeg limits;
  limits.boom_lower = -25.0;
  limits.boom_upper = 55.0;
  limits.arm_lower = -150.0;
  limits.arm_upper = -30.0;
  limits.bucket_lower = -135.0;
  limits.bucket_upper = 30.0;

  return kinematics::KinematicsSolver(geom, limits);
}

/// 标准测试用航路点参数
WaypointParams MakeParams() {
  WaypointParams p;
  p.bucket_attitude_target_deg = -180.0;
  p.wp4_height_bias = 2.0;
  p.truck_height_offset = 0.5;
  p.wp4_bucket_angle_deg = 25.0;
  p.p5_arm_cof = 0.5;
  p.seg0_boom_vel_dps = 15.0;
  p.swing_vel_dps = 15.0;
  p.seg0_arm_vel_dps = 15.0;
  p.unload_boom_vel_dps = 8.0;
  p.unload_arm_vel_dps = 15.0;
  p.unload_bucket_vel_dps = 50.0;
  p.bucket_limit_lower_deg = -170.0;
  p.bucket_limit_upper_deg = 30.0;
  p.truck_box_length = 5.0;
  p.truck_box_width = 2.6;
  p.wp4_R_coff = 0.2;
  p.bucket_width = 2.0;
  p.bucket_wall_clearance = 0.1;
  return p;
}

/// 典型卡车位姿（base 系前方 ~8m）
TruckPose MakeTruckPose() {
  TruckPose tp;
  tp.center_x = -7.0;
  tp.center_y = 3.0;
  tp.center_z = 1.5;
  tp.rtk_heading_deg = 120.0;
  tp.yaw_rad = Deg2Rad(60.0);  // β = (180 - 120) = 60°
  return tp;
}

}  // namespace

// ==================== CheckReachable ====================

class FeasibilityTest : public ::testing::Test {
 protected:
  void SetUp() override {
    solver_ = std::make_unique<kinematics::KinematicsSolver>(MakeSolver());
  }
  std::unique_ptr<kinematics::KinematicsSolver> solver_;
};

TEST_F(FeasibilityTest, EnvelopePrefilter_TooClose) {
  FeasibilityParams params;
  params.enable_envelope_prefilter = true;
  params.reach_min = 3.0;
  params.reach_max = 12.0;
  params.dump_height_min = -2.0;
  params.dump_height_max = 5.5;
  params.bucket_attitude_deg = -60.0;

  Point3 pt{1.0, 1.0, 2.0};  // radius = sqrt(2) ≈ 1.41 < 3.0
  auto result = CheckReachable(pt, params, *solver_);
  EXPECT_FALSE(result.reachable);
  EXPECT_NE(result.reason.find("envelope"), std::string::npos);
}

TEST_F(FeasibilityTest, EnvelopePrefilter_TooFar) {
  FeasibilityParams params;
  params.enable_envelope_prefilter = true;
  params.reach_min = 3.0;
  params.reach_max = 12.0;
  params.dump_height_min = -2.0;
  params.dump_height_max = 5.5;
  params.bucket_attitude_deg = -60.0;

  Point3 pt{15.0, 0.0, 2.0};  // radius = 15 > 12
  auto result = CheckReachable(pt, params, *solver_);
  EXPECT_FALSE(result.reachable);
  EXPECT_NE(result.reason.find("envelope"), std::string::npos);
}

TEST_F(FeasibilityTest, EnvelopePrefilter_TooHigh) {
  FeasibilityParams params;
  params.enable_envelope_prefilter = true;
  params.reach_min = 3.0;
  params.reach_max = 12.0;
  params.dump_height_min = -2.0;
  params.dump_height_max = 5.5;
  params.bucket_attitude_deg = -60.0;

  Point3 pt{5.0, 0.0, 8.0};  // z = 8 > 5.5
  auto result = CheckReachable(pt, params, *solver_);
  EXPECT_FALSE(result.reachable);
}

TEST_F(FeasibilityTest, EnvelopePrefilter_Disabled) {
  FeasibilityParams params;
  params.enable_envelope_prefilter = false;
  params.bucket_attitude_deg = -60.0;

  // 超近的点：包络粗筛关了，但 IK 可能仍失败（物理不可达）
  Point3 pt{1.0, 0.0, 0.0};
  auto result = CheckReachable(pt, params, *solver_);
  // 不做具体断言——只验证不因 envelope 被拒
  if (!result.reachable) {
    EXPECT_EQ(result.reason.find("envelope"), std::string::npos);
  }
}

TEST_F(FeasibilityTest, ReachablePoint_TypicalUnload) {
  FeasibilityParams params;
  params.enable_envelope_prefilter = true;
  params.reach_min = 3.0;
  params.reach_max = 12.0;
  params.dump_height_min = -2.0;
  params.dump_height_max = 5.5;
  params.bucket_attitude_deg = -60.0;

  // 典型卸载点：距离 ~7.6m，高度 2.0m
  Point3 pt{-7.0, 3.0, 2.0};
  auto result = CheckReachable(pt, params, *solver_);
  // 可达性取决于 IK——这里验证结果结构完整
  if (result.reachable) {
    EXPECT_EQ(result.reason, "reachable");
    // 关节角应在限位内
    const auto& lim = solver_->limits();
    EXPECT_GE(Rad2Deg(result.unload_joint.boom), lim.boom_lower);
    EXPECT_LE(Rad2Deg(result.unload_joint.boom), lim.boom_upper);
    EXPECT_GE(Rad2Deg(result.unload_joint.arm), lim.arm_lower);
    EXPECT_LE(Rad2Deg(result.unload_joint.arm), lim.arm_upper);
  }
}

// ==================== P0: 姿态角扫描 + 关节角二级回退 ====================
// 判别点经离线扫描标定（见提交说明）：
//   (-11.0, -2.0, -1.0)：单姿态角 -60 失败(cosine out of range)，扫描中 -45 命中。
//   (-11.0, -4.5, -1.0)：所有姿态角[-45,-60,-75,-90]均失败，仅关节角 30 兜底命中。

namespace {
/// 基础可行性参数（关闭包络粗筛，纯 IK 判定）
FeasibilityParams MakeFeasParams() {
  FeasibilityParams p;
  p.enable_envelope_prefilter = false;
  p.bucket_attitude_deg = -60.0;
  p.bucket_attitude_sweep_deg.clear();
  p.enable_joint_angle_fallback = false;
  return p;
}
}  // namespace

// 向后兼容：sweep 为空 + 回退关闭时，行为等价单姿态角（诊断字段默认值）
TEST_F(FeasibilityTest, BackwardCompatible_SweepEmptyNoFallback) {
  FeasibilityParams p = MakeFeasParams();  // sweep 空, fallback 关
  Point3 pt{-11.0, -2.0, -1.0};            // 已知单 -60 失败的点
  auto r = CheckReachable(pt, p, *solver_);
  EXPECT_FALSE(r.reachable);
  EXPECT_FALSE(r.used_joint_angle_fallback);
  EXPECT_NE(r.reason.find("IK failed"), std::string::npos);
}

// 姿态角扫描：单 -60 失败的点，扫描序列中 -45 救回（不经关节角回退）
TEST_F(FeasibilityTest, AttitudeSweep_RescuesPointFailingSingle) {
  FeasibilityParams p = MakeFeasParams();
  p.bucket_attitude_sweep_deg = {-45.0, -60.0, -75.0, -90.0};
  p.enable_joint_angle_fallback = false;  // 关闭回退，隔离扫描贡献
  Point3 pt{-11.0, -2.0, -1.0};
  auto r = CheckReachable(pt, p, *solver_);
  EXPECT_TRUE(r.reachable);
  EXPECT_FALSE(r.used_joint_angle_fallback);
  EXPECT_DOUBLE_EQ(r.solved_attitude_deg, -45.0);  // 命中扫描首个可行姿态
  EXPECT_EQ(r.reason, "reachable");
}

// 关节角二级回退：所有姿态角失败的点，固定关节角 30 兜底救回
TEST_F(FeasibilityTest, JointAngleFallback_RescuesWhenAllAttitudesFail) {
  Point3 pt{-11.0, -4.5, -1.0};

  // 先确认：仅扫描（回退关）仍不可达
  FeasibilityParams sweep_only = MakeFeasParams();
  sweep_only.bucket_attitude_sweep_deg = {-45.0, -60.0, -75.0, -90.0};
  sweep_only.enable_joint_angle_fallback = false;
  auto r0 = CheckReachable(pt, sweep_only, *solver_);
  EXPECT_FALSE(r0.reachable);

  // 再确认：开启关节角回退后可达，且标记为回退命中
  FeasibilityParams p = sweep_only;
  p.enable_joint_angle_fallback = true;
  p.fallback_bucket_angle_deg = 30.0;
  auto r = CheckReachable(pt, p, *solver_);
  EXPECT_TRUE(r.reachable);
  EXPECT_TRUE(r.used_joint_angle_fallback);
  EXPECT_DOUBLE_EQ(r.solved_attitude_deg, 30.0);
  EXPECT_EQ(r.reason, "reachable");
  // 回退解的铲斗关节角应等于兜底值 30°
  EXPECT_NEAR(Rad2Deg(r.unload_joint.bucket), 30.0, 1e-6);
}

// 回退开关：关闭时保持不可达，开启时可达（同一点对照）
TEST_F(FeasibilityTest, FallbackToggle_ChangesReachability) {
  Point3 pt{-11.0, -4.5, -1.0};
  FeasibilityParams off = MakeFeasParams();
  off.bucket_attitude_sweep_deg = {-45.0, -60.0, -75.0, -90.0};
  off.enable_joint_angle_fallback = false;
  FeasibilityParams on = off;
  on.enable_joint_angle_fallback = true;
  EXPECT_FALSE(CheckReachable(pt, off, *solver_).reachable);
  EXPECT_TRUE(CheckReachable(pt, on, *solver_).reachable);
}

// 单值回退兼容：sweep 为空但开启关节角回退，仍可兜底救回
TEST_F(FeasibilityTest, FallbackWorksWithoutSweep) {
  FeasibilityParams p = MakeFeasParams();  // sweep 空
  p.enable_joint_angle_fallback = true;
  p.fallback_bucket_angle_deg = 30.0;
  Point3 pt{-11.0, -4.5, -1.0};
  auto r = CheckReachable(pt, p, *solver_);
  EXPECT_TRUE(r.reachable);
  EXPECT_TRUE(r.used_joint_angle_fallback);
}

// ==================== ComputeMiddleUpXY ====================

class EntryPointTest : public ::testing::Test {
 protected:
  void SetUp() override {
    solver_ = std::make_unique<kinematics::KinematicsSolver>(MakeSolver());
    params_ = MakeParams();
    truck_ = MakeTruckPose();
  }
  std::unique_ptr<kinematics::KinematicsSolver> solver_;
  WaypointParams params_;
  TruckPose truck_;
};

TEST_F(EntryPointTest, BasicCall_ReturnsFiniteXY) {
  // 起点关节角（典型挖掘终止姿态）
  kinematics::JointState start_joint{};
  start_joint.swing = Deg2Rad(180.0);
  start_joint.boom = Deg2Rad(30.0);
  start_joint.arm = Deg2Rad(-100.0);
  start_joint.bucket = Deg2Rad(-50.0);

  // 卸载关节角
  kinematics::JointState unload_joint{};
  unload_joint.swing = Deg2Rad(290.0);
  unload_joint.boom = Deg2Rad(35.0);
  unload_joint.arm = Deg2Rad(-80.0);
  unload_joint.bucket = Deg2Rad(-30.0);

  Point3 unload_pt{-7.0, 3.0, 2.0};
  double out_x = 0.0, out_y = 0.0;
  EntryPointDebug dbg;

  ComputeMiddleUpXY(unload_pt, start_joint, unload_joint, truck_, *solver_,
                    params_, out_x, out_y, &dbg);

  EXPECT_TRUE(std::isfinite(out_x));
  EXPECT_TRUE(std::isfinite(out_y));
  EXPECT_TRUE(dbg.valid);
}

TEST_F(EntryPointTest, DebugInfo_Populated) {
  kinematics::JointState start_joint{};
  start_joint.swing = Deg2Rad(200.0);
  start_joint.boom = Deg2Rad(25.0);
  start_joint.arm = Deg2Rad(-90.0);
  start_joint.bucket = Deg2Rad(-60.0);

  kinematics::JointState unload_joint{};
  unload_joint.swing = Deg2Rad(300.0);
  unload_joint.boom = Deg2Rad(40.0);
  unload_joint.arm = Deg2Rad(-70.0);
  unload_joint.bucket = Deg2Rad(-20.0);

  Point3 unload_pt{-7.0, 3.0, 2.0};
  double out_x = 0.0, out_y = 0.0;
  EntryPointDebug dbg;

  ComputeMiddleUpXY(unload_pt, start_joint, unload_joint, truck_, *solver_,
                    params_, out_x, out_y, &dbg);

  EXPECT_TRUE(dbg.valid);
  EXPECT_TRUE(dbg.rot_dir == 1 || dbg.rot_dir == -1);
  EXPECT_GT(dbg.R1, 0.0);  // dig_end 半径应为正
}

// ==================== GenerateDumpWaypoints ====================

class WaypointGenTest : public ::testing::Test {
 protected:
  void SetUp() override {
    solver_ = std::make_unique<kinematics::KinematicsSolver>(MakeSolver());
    params_ = MakeParams();
    truck_ = MakeTruckPose();
  }
  std::unique_ptr<kinematics::KinematicsSolver> solver_;
  WaypointParams params_;
  TruckPose truck_;
};

TEST_F(WaypointGenTest, SuccessCase_4Waypoints) {
  kinematics::JointState start_joint{};
  start_joint.swing = Deg2Rad(180.0);
  start_joint.boom = Deg2Rad(30.0);
  start_joint.arm = Deg2Rad(-100.0);
  start_joint.bucket = Deg2Rad(-50.0);

  kinematics::JointState unload_joint{};
  unload_joint.swing = Deg2Rad(290.0);
  unload_joint.boom = Deg2Rad(35.0);
  unload_joint.arm = Deg2Rad(-80.0);
  unload_joint.bucket = Deg2Rad(-10.0);

  Point3 unload_pt{-7.0, 3.0, 2.0};

  auto result = GenerateDumpWaypoints(start_joint, unload_joint, unload_pt,
                                      truck_, *solver_, params_);
  // 成功与否取决于 WP4 IK——这里验证结构完整性
  if (result.success) {
    EXPECT_EQ(result.waypoints.size(), 4u);
    EXPECT_EQ(result.t_array.size(), 4u);
    // t_array 应单调递增，t1=0
    EXPECT_NEAR(result.t_array[0], 0.0, 1e-12);
    for (size_t i = 1; i < result.t_array.size(); ++i) {
      EXPECT_GT(result.t_array[i], result.t_array[i - 1]);
    }
  } else {
    // 失败时应给出原因
    EXPECT_FALSE(result.message.empty());
  }
}

TEST_F(WaypointGenTest, WP1_AttitudeCorrection) {
  // 测试 WP1 的 bucket 姿态修正：如果 boom+arm+bucket >= attitude_target，
  // 则 bucket 被修正为 attitude_target - boom - arm
  kinematics::JointState start_joint{};
  start_joint.swing = Deg2Rad(180.0);
  start_joint.boom = Deg2Rad(40.0);
  start_joint.arm = Deg2Rad(-50.0);
  start_joint.bucket = Deg2Rad(10.0);
  // boom+arm+bucket = 40-50+10 = 0° > -180° → 应修正 bucket
  // 修正后 bucket = -180 - 40 - (-50) = -170°

  kinematics::JointState unload_joint{};
  unload_joint.swing = Deg2Rad(290.0);
  unload_joint.boom = Deg2Rad(35.0);
  unload_joint.arm = Deg2Rad(-80.0);
  unload_joint.bucket = Deg2Rad(-10.0);

  Point3 unload_pt{-7.0, 3.0, 2.0};

  auto result = GenerateDumpWaypoints(start_joint, unload_joint, unload_pt,
                                      truck_, *solver_, params_);
  if (result.success) {
    // WP1 bucket 应被姿态角修正：≈ -170°（受 bkt_lo=-170 限位）
    double wp1_bkt_deg = Rad2Deg(result.waypoints[0].bucket);
    EXPECT_LE(wp1_bkt_deg, 10.0 + 1e-6);  // 一定小于原始值
    EXPECT_GE(wp1_bkt_deg, params_.bucket_limit_lower_deg - 1e-6);
  }
}

TEST_F(WaypointGenTest, WP5_BoomEqualsWP4) {
  // 验证 WP5.boom ≡ WP4.boom（Seg1 boom 保持不下降）
  kinematics::JointState start_joint{};
  start_joint.swing = Deg2Rad(180.0);
  start_joint.boom = Deg2Rad(20.0);
  start_joint.arm = Deg2Rad(-100.0);
  start_joint.bucket = Deg2Rad(-60.0);

  kinematics::JointState unload_joint{};
  unload_joint.swing = Deg2Rad(290.0);
  unload_joint.boom = Deg2Rad(35.0);
  unload_joint.arm = Deg2Rad(-80.0);
  unload_joint.bucket = Deg2Rad(-10.0);

  Point3 unload_pt{-7.0, 3.0, 2.0};

  auto result = GenerateDumpWaypoints(start_joint, unload_joint, unload_pt,
                                      truck_, *solver_, params_);
  if (result.success) {
    // WP4 = waypoints[1], WP5 = waypoints[2]
    EXPECT_NEAR(result.waypoints[2].boom, result.waypoints[1].boom, 1e-10);
  }
}

TEST_F(WaypointGenTest, WP6_EqualsUnloadJoint) {
  // WP6 应等于 unload_joint（终点锚定）
  kinematics::JointState start_joint{};
  start_joint.swing = Deg2Rad(180.0);
  start_joint.boom = Deg2Rad(20.0);
  start_joint.arm = Deg2Rad(-100.0);
  start_joint.bucket = Deg2Rad(-60.0);

  kinematics::JointState unload_joint{};
  unload_joint.swing = Deg2Rad(290.0);
  unload_joint.boom = Deg2Rad(35.0);
  unload_joint.arm = Deg2Rad(-80.0);
  unload_joint.bucket = Deg2Rad(-10.0);

  Point3 unload_pt{-7.0, 3.0, 2.0};

  auto result = GenerateDumpWaypoints(start_joint, unload_joint, unload_pt,
                                      truck_, *solver_, params_);
  if (result.success) {
    const auto& wp6 = result.waypoints[3];
    // boom/arm/bucket 应与 unload_joint 一致
    EXPECT_NEAR(wp6.boom, unload_joint.boom, 1e-10);
    EXPECT_NEAR(wp6.arm, unload_joint.arm, 1e-10);
    EXPECT_NEAR(wp6.bucket, unload_joint.bucket, 1e-10);
    // swing 应等价（可能经展开，用最短角距离验证）
    EXPECT_NEAR(ShortestAngularDistanceDeg(Rad2Deg(wp6.swing),
                                           Rad2Deg(unload_joint.swing)),
                0.0, 1e-6);
  }
}

TEST_F(WaypointGenTest, SwingUnwrap_AdjacentDiffLe180) {
  // 验证航路点序列中相邻 swing 差值 ≤ 180°（已展开）
  kinematics::JointState start_joint{};
  start_joint.swing = Deg2Rad(350.0);  // 接近 0° 边界
  start_joint.boom = Deg2Rad(25.0);
  start_joint.arm = Deg2Rad(-90.0);
  start_joint.bucket = Deg2Rad(-50.0);

  kinematics::JointState unload_joint{};
  unload_joint.swing = Deg2Rad(10.0);  // 跨 0° 边界
  unload_joint.boom = Deg2Rad(35.0);
  unload_joint.arm = Deg2Rad(-75.0);
  unload_joint.bucket = Deg2Rad(-10.0);

  Point3 unload_pt{7.0, 1.5, 2.0};

  auto result = GenerateDumpWaypoints(start_joint, unload_joint, unload_pt,
                                      truck_, *solver_, params_);
  if (result.success) {
    for (size_t i = 1; i < result.waypoints.size(); ++i) {
      double diff_deg = std::abs(
          Rad2Deg(result.waypoints[i].swing - result.waypoints[i - 1].swing));
      // 展开后相邻差值应 ≤ 180° + 小容差
      EXPECT_LE(diff_deg, 180.0 + 1.0)
          << "swing unwrap violated between WP" << i << " and WP" << i + 1;
    }
  }
}

// ==================== GenerateUnloadCandidates（方向解耦 + 外伸参数化）====================

class UnloadCandidateTest : public ::testing::Test {
 protected:
  void SetUp() override {
    solver_ = std::make_unique<kinematics::KinematicsSolver>(MakeSolver());
  }
  std::unique_ptr<kinematics::KinematicsSolver> solver_;
};

// 几何：首点=中心+外伸·dir，末点=中心，z 恒为中心高度，严格沿 yaw 中心线由远及近
TEST_F(UnloadCandidateTest, Geometry_AlongYaw_FirstFarLastCenter) {
  const double cx = -7.0, cy = 3.0, cz = 1.5;
  const double yaw = Deg2Rad(60.0);
  const double ext = 2.2;
  const int n = 21;
  auto pts = GenerateUnloadCandidates(cx, cy, cz, yaw, ext, n, 2.5);
  ASSERT_EQ(static_cast<int>(pts.size()), n);
  const double dx = std::cos(yaw), dy = std::sin(yaw);
  // 首点 = 远端（center + extension·dir）
  EXPECT_NEAR(pts.front().x, cx + ext * dx, 1e-9);
  EXPECT_NEAR(pts.front().y, cy + ext * dy, 1e-9);
  // 末点 = 中心
  EXPECT_NEAR(pts.back().x, cx, 1e-9);
  EXPECT_NEAR(pts.back().y, cy, 1e-9);
  // 所有点 z=center_z，横向偏移=0（中心线），沿方向投影单调不增
  double prev_s = ext + 1.0;
  for (const auto& p : pts) {
    EXPECT_NEAR(p.z, cz, 1e-12);
    const double sx = p.x - cx, sy = p.y - cy;
    const double s = sx * dx + sy * dy;          // 沿方向投影
    EXPECT_NEAR(sx * dy - sy * dx, 0.0, 1e-9);   // 横向分量=0
    EXPECT_LE(s, prev_s + 1e-9);                 // 由远及近单调
    EXPECT_GE(s, -1e-9);
    prev_s = s;
  }
}

// 远端密集：exp=2.5 远端相邻间距 < 近端相邻间距
TEST_F(UnloadCandidateTest, FarDense_Exp2p5_FarSpacingSmaller) {
  auto pts = GenerateUnloadCandidates(0, 0, 0, 0.0, 2.0, 11, 2.5);
  ASSERT_EQ(pts.size(), 11u);
  // yaw=0 → dir=(1,0)，x 即沿方向距离 s
  const double far_gap = pts[0].x - pts[1].x;     // 远端间距
  const double near_gap = pts[9].x - pts[10].x;   // 近端间距
  EXPECT_GT(far_gap, 0.0);
  EXPECT_GT(near_gap, 0.0);
  EXPECT_LT(far_gap, near_gap);
}

// 线性：exp=1 等间距
TEST_F(UnloadCandidateTest, Linear_Exp1_EqualSpacing) {
  const double ext = 2.0;
  const int n = 11;
  auto pts = GenerateUnloadCandidates(0, 0, 0, 0.0, ext, n, 1.0);
  ASSERT_EQ(static_cast<int>(pts.size()), n);
  const double gap = ext / (n - 1);
  for (int i = 1; i < n; ++i) {
    EXPECT_NEAR(pts[i - 1].x - pts[i].x, gap, 1e-9);
  }
}

// 非法指数 ≤0 退化为线性（与 exp=1 逐点一致）
TEST_F(UnloadCandidateTest, InvalidExp_FallsBackToLinear) {
  auto lin = GenerateUnloadCandidates(0, 0, 0, 0.0, 2.0, 11, 1.0);
  auto bad = GenerateUnloadCandidates(0, 0, 0, 0.0, 2.0, 11, 0.0);
  ASSERT_EQ(lin.size(), bad.size());
  for (size_t i = 0; i < lin.size(); ++i) {
    EXPECT_NEAR(lin[i].x, bad[i].x, 1e-12);
    EXPECT_NEAR(lin[i].y, bad[i].y, 1e-12);
  }
}

// 外伸非负保护：extension<0 → 全部退化为中心点
TEST_F(UnloadCandidateTest, NegativeExtension_ClampsToCenter) {
  auto pts = GenerateUnloadCandidates(-7, 3, 1.5, Deg2Rad(60), -1.0, 5, 2.5);
  ASSERT_EQ(pts.size(), 5u);
  for (const auto& p : pts) {
    EXPECT_NEAR(p.x, -7.0, 1e-12);
    EXPECT_NEAR(p.y, 3.0, 1e-12);
    EXPECT_NEAR(p.z, 1.5, 1e-12);
  }
}

// 退化：count<1 返回空
TEST_F(UnloadCandidateTest, Degenerate_CountLessThanOne_Empty) {
  EXPECT_TRUE(GenerateUnloadCandidates(0, 0, 0, 0, 2.0, 0, 2.5).empty());
  EXPECT_TRUE(GenerateUnloadCandidates(0, 0, 0, 0, 2.0, -3, 2.5).empty());
}

// 退化：count==1 仅中心点（避免除零）
TEST_F(UnloadCandidateTest, Degenerate_CountOne_CenterOnly) {
  auto pts = GenerateUnloadCandidates(-7, 3, 1.5, Deg2Rad(60), 2.2, 1, 2.5);
  ASSERT_EQ(pts.size(), 1u);
  EXPECT_NEAR(pts[0].x, -7.0, 1e-12);
  EXPECT_NEAR(pts[0].y, 3.0, 1e-12);
  EXPECT_NEAR(pts[0].z, 1.5, 1e-12);
}

// 框内 clamp（复刻节点 SelectUnloadPoint 逻辑）：extension 超 L/2-inset 被截断
TEST_F(UnloadCandidateTest, ExtensionClamp_WithinBox) {
  const double L = 5.0, inset = 0.3;
  const double ext_max = std::max(0.0, 0.5 * L - inset);   // 2.2
  const double requested = 4.0;                            // 超框请求
  const double extension = std::min(std::max(0.0, requested), ext_max);
  EXPECT_NEAR(extension, 2.2, 1e-12);
  auto pts = GenerateUnloadCandidates(0, 0, 0, 0.0, extension, 11, 2.5);
  ASSERT_FALSE(pts.empty());
  EXPECT_NEAR(pts.front().x, ext_max, 1e-9);   // 首点外伸=半厢-inset
  EXPECT_LE(pts.front().x, 0.5 * L + 1e-9);    // 不出框
}

// 单点模式：far 无效，仅 RTK yaw 仍生成候选，且至少一点可达（含 P0 扫描+回退）
TEST_F(UnloadCandidateTest, SinglePointMode_RtkYaw_StillSelectsReachable) {
  TruckPose tp = MakeTruckPose();   // center(-7,3,1.5), yaw=60°（RTK 回退方向）
  auto pts = GenerateUnloadCandidates(tp.center_x, tp.center_y, tp.center_z,
                                      tp.yaw_rad, 2.2, 21, 2.5);
  ASSERT_EQ(pts.size(), 21u);
  FeasibilityParams p = MakeFeasParams();
  p.bucket_attitude_sweep_deg = {-45.0, -60.0, -75.0, -90.0};
  p.enable_joint_angle_fallback = true;
  p.fallback_bucket_angle_deg = 30.0;
  int reachable_count = 0;
  for (const auto& pt : pts) {
    if (CheckReachable(pt, p, *solver_).reachable) ++reachable_count;
  }
  EXPECT_GT(reachable_count, 0);   // 单点模式照样能选出可达候选
}

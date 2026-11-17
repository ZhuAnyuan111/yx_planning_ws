#pragma once

/// @file dump_feasibility.h
/// @brief 卸载点可行性检查（真实 IK 判定 + 可选的包络粗筛）。
///
/// 求解策略（P0 鲁棒性增强，对齐 MATLAB UP.m 的两级回退）：
///   1. 姿态角扫描：依次用 bucket_attitude_sweep_deg 中的多个齿尖姿态角调用
///      swing_center_inverse_by_bucket_attitude，取首个通过关节限位的解；
///      sweep 为空时退化为仅用单值 bucket_attitude_deg（向后兼容）。
///   2. 关节角二级回退：若全部姿态角均失败且 enable_joint_angle_fallback=true，
///      再用固定铲斗关节角 fallback_bucket_angle_deg 调用
///      swing_center_inverse_by_bucket_angle 兜底（人工可自适应铲斗姿态的等价实现）。
/// 求解得到的关节角同时作为后续航路点生成的终点（unload_joint）。

#include <string>
#include <vector>

#include <kinematics/kinematics.hpp>

namespace dump_trajectory_planner {

/// 3 维笛卡尔点（base 系）
struct Point3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

/// 卸载点可行性检查参数
struct FeasibilityParams {
  // ---- 可选包络粗筛（IK 前的快速过滤） ----
  bool enable_envelope_prefilter = true;
  double reach_min = 3.0;         // 水平半径最小值 (m)
  double reach_max = 12.0;        // 水平半径最大值 (m)
  double dump_height_min = 1.0;   // 卸载点最低高度 (m)
  double dump_height_max = 7.5;   // 卸载点最高高度 (m)

  // ---- IK 姿态角 ----
  double bucket_attitude_deg = -90.0;  // 卸载姿态（deg），负值表示齿尖朝下

  // ---- P0: 姿态角扫描序列（依次尝试，取首个可行解）----
  // 为空时仅使用上面的单值 bucket_attitude_deg（向后兼容）。
  std::vector<double> bucket_attitude_sweep_deg;

  // ---- P0: 关节角二级回退（姿态角全部失败后兜底，对齐 MATLAB UP.m jointbucket）----
  bool enable_joint_angle_fallback = true;
  double fallback_bucket_angle_deg = 30.0;  // 兜底固定铲斗关节角 (deg)
};

/// 检查结果
struct FeasibilityResult {
  bool reachable = false;
  std::string reason;
  kinematics::JointState unload_joint;  // 卸载点关节角（rad），仅在 reachable=true 时有效

  // ---- 诊断信息（仅在 reachable=true 时有意义）----
  bool used_joint_angle_fallback = false;  // 是否经关节角二级回退命中
  double solved_attitude_deg = 0.0;        // 命中的姿态角；回退时为兜底关节角
};

/// 卸载点可行性检查
/// @param unload_point 卸载点笛卡尔位置 (base 系)
/// @param params       可行性参数
/// @param solver       运动学求解器
FeasibilityResult CheckReachable(const Point3& unload_point,
                                 const FeasibilityParams& params,
                                 const kinematics::KinematicsSolver& solver);

}  // namespace dump_trajectory_planner

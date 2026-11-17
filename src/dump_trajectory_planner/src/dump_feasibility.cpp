#include "dump_trajectory_planner/dump_feasibility.h"

#include <cmath>
#include <sstream>

namespace dump_trajectory_planner {

FeasibilityResult CheckReachable(const Point3& unload_point,
                                 const FeasibilityParams& params,
                                 const kinematics::KinematicsSolver& solver) {
  FeasibilityResult r;

  // ---- 1. 可选包络粗筛 ----
  if (params.enable_envelope_prefilter) {
    const double radius = std::sqrt(unload_point.x * unload_point.x +
                                     unload_point.y * unload_point.y);
    if (radius < params.reach_min) {
      std::ostringstream oss;
      oss << "envelope: radius=" << radius
          << " < reach_min=" << params.reach_min;
      r.reason = oss.str();
      return r;
    }
    if (radius > params.reach_max) {
      std::ostringstream oss;
      oss << "envelope: radius=" << radius
          << " > reach_max=" << params.reach_max;
      r.reason = oss.str();
      return r;
    }
    if (unload_point.z < params.dump_height_min) {
      std::ostringstream oss;
      oss << "envelope: z=" << unload_point.z
          << " < dump_height_min=" << params.dump_height_min;
      r.reason = oss.str();
      return r;
    }
    if (unload_point.z > params.dump_height_max) {
      std::ostringstream oss;
      oss << "envelope: z=" << unload_point.z
          << " > dump_height_max=" << params.dump_height_max;
      r.reason = oss.str();
      return r;
    }
  }

  // ---- 2. 真实 IK 判定（P0：姿态角扫描 + 关节角二级回退）----
  // 2a. 构造姿态角尝试序列：sweep 非空则用 sweep，否则退化为单值 bucket_attitude_deg。
  std::vector<double> attitudes = params.bucket_attitude_sweep_deg;
  if (attitudes.empty()) attitudes.push_back(params.bucket_attitude_deg);

  std::string last_msg;
  for (const double att : attitudes) {
    kinematics::SwingBaseIkRequest req;
    req.target_pose.x = unload_point.x;
    req.target_pose.y = unload_point.y;
    req.target_pose.z = unload_point.z;
    req.target_pose.alpha = 0.0;  // 未使用（由 bucket_attitude_deg 覆盖）
    req.bucket_attitude_deg = att;
    const auto ik = solver.swing_center_inverse_by_bucket_attitude(req);
    if (ik.success) {
      r.reachable = true;
      r.unload_joint = ik.q;
      r.used_joint_angle_fallback = false;
      r.solved_attitude_deg = att;
      r.reason = "reachable";
      return r;
    }
    last_msg = ik.message;
  }

  // 2b. 二级回退：固定铲斗关节角（对齐 MATLAB UP.m 的 jointbucket 兜底）。
  //     人工卸载时会自适应铲斗姿态，等价于放开姿态角约束改用关节角求解。
  if (params.enable_joint_angle_fallback) {
    kinematics::SwingBaseIkRequest req;
    req.target_pose.x = unload_point.x;
    req.target_pose.y = unload_point.y;
    req.target_pose.z = unload_point.z;
    req.target_pose.alpha = 0.0;
    req.bucket_angle_deg = params.fallback_bucket_angle_deg;
    const auto ik = solver.swing_center_inverse_by_bucket_angle(req);
    if (ik.success) {
      r.reachable = true;
      r.unload_joint = ik.q;
      r.used_joint_angle_fallback = true;
      r.solved_attitude_deg = params.fallback_bucket_angle_deg;
      r.reason = "reachable";
      return r;
    }
    last_msg = ik.message;
  }

  std::ostringstream oss;
  oss << "IK failed (all attitudes" 
      << (params.enable_joint_angle_fallback ? " + joint-angle fallback" : "")
      << "): " << last_msg;
  r.reason = oss.str();
  return r;
}

}  // namespace dump_trajectory_planner

#include "kinematics/kinematics.hpp"

#include <algorithm>
#include <cmath>

namespace kinematics {

namespace {
constexpr double kPi = 3.14159265358979323846;

inline double deg_to_rad(double degrees) {
  return degrees * kPi / 180.0;
}

inline double rad_to_deg(double radians) {
  return radians * 180.0 / kPi;
}

inline double clamp_unit(double value) {
  return std::clamp(value, -1.0, 1.0);
}

inline double get_param_double(ros::NodeHandle& nh, const std::string& name) {
  double value = 0.0;
  nh.param<double>(name, value, 0.0);
  return value;
}
}  // namespace

// ==================== 构造函数 ====================

KinematicsSolver::KinematicsSolver(ros::NodeHandle& nh,
                                   const std::string& param_prefix) {
  const std::string p = param_prefix;
  geometry_.boom_length = get_param_double(nh, p + "/boom_length");
  geometry_.arm_length = get_param_double(nh, p + "/arm_length");
  geometry_.bucket_tooth_length = get_param_double(nh, p + "/bucket_tooth_length");
  geometry_.boom_pivot_x = get_param_double(nh, p + "/boom_pivot_x");
  geometry_.boom_pivot_y = get_param_double(nh, p + "/boom_pivot_y");
  geometry_.boom_pivot_z = get_param_double(nh, p + "/boom_pivot_z");

  limits_.boom_lower = get_param_double(nh, p + "/boom_joint_lower");
  limits_.boom_upper = get_param_double(nh, p + "/boom_joint_upper");
  limits_.arm_lower = get_param_double(nh, p + "/arm_joint_lower");
  limits_.arm_upper = get_param_double(nh, p + "/arm_joint_upper");
  limits_.bucket_lower = get_param_double(nh, p + "/bucket_joint_lower");
  limits_.bucket_upper = get_param_double(nh, p + "/bucket_joint_upper");
}

KinematicsSolver::KinematicsSolver(const LinkGeometry& geometry,
                                   const JointLimitsDeg& limits)
    : geometry_(geometry), limits_(limits) {}

// ==================== Forward Kinematics ====================

Pose3D KinematicsSolver::swing_center_forward(const JointState& q) const {
  const double boom_angle = q.boom;
  const double arm_angle = q.boom + q.arm;
  const double bucket_angle = q.boom + q.arm + q.bucket;

  Pose3D pose;
  const double radial_distance = geometry_.boom_pivot_x +
      geometry_.boom_length * std::cos(boom_angle) +
      geometry_.arm_length * std::cos(arm_angle) +
      geometry_.bucket_tooth_length * std::cos(bucket_angle);

  // swing 约定（与 swing_center_inverse 的 swing = atan2(y,x)+180 互逆）：
  // swing=0 时臂架指向 -x（回转零位在机体后方），故水平方向角 = swing - 180°。
  // 曾误用 cos/sin(swing) 直接当方向角，导致 FK 位置与 IK 目标相差 180°
  // （可视化臂架画在真实位置对面，绕挖机中心镜像）。
  const double dir_rad = q.swing - kPi;
  pose.x = std::cos(dir_rad) * radial_distance;
  pose.y = std::sin(dir_rad) * radial_distance + geometry_.boom_pivot_y;
  pose.z = geometry_.boom_pivot_z +
      geometry_.boom_length * std::sin(boom_angle) +
      geometry_.arm_length * std::sin(arm_angle) +
      geometry_.bucket_tooth_length * std::sin(bucket_angle);
  pose.alpha = bucket_angle;
  return pose;
}

Pose2D KinematicsSolver::boom_pivot_forward(const JointState& q) const {
  const double boom_angle = q.boom;
  const double arm_angle = q.boom + q.arm;
  const double bucket_angle = q.boom + q.arm + q.bucket;

  Pose2D pose;
  pose.x = geometry_.boom_length * std::cos(boom_angle) +
           geometry_.arm_length * std::cos(arm_angle) +
           geometry_.bucket_tooth_length * std::cos(bucket_angle);
  pose.z = geometry_.boom_length * std::sin(boom_angle) +
           geometry_.arm_length * std::sin(arm_angle) +
           geometry_.bucket_tooth_length * std::sin(bucket_angle);
  pose.alpha = bucket_angle;
  return pose;
}

// ==================== Inverse Kinematics ====================

IkResult KinematicsSolver::swing_center_inverse_by_bucket_angle(
    const SwingBaseIkRequest& request) const {
  IkResult result;
  const Pose3D& target = request.target_pose;
  const double bucket_angle_deg =
      request.bucket_angle_deg.value_or(rad_to_deg(target.alpha));
  // 铲斗长度：优先使用覆盖值（0 表示目标点为斗杆-铲斗铰接点）
  const double bucket_len = request.bucket_tooth_length_override.value_or(
      geometry_.bucket_tooth_length);

  // swing 角计算（照 MATLAB calculate_swing）：
  // swing = (atan2d(y, x) + 180) mod 360
  const double swing_rad = std::atan2(target.y - geometry_.boom_pivot_y, target.x);
  double swing_deg = rad_to_deg(swing_rad) + 180.0;
  if (swing_deg > 360.0) swing_deg -= 360.0;
  if (swing_deg < 0.0) swing_deg += 360.0;

  const double plane_distance = std::abs(std::cos(swing_rad)) < 1e-9 ?
      (target.y - geometry_.boom_pivot_y) / std::sin(swing_rad) :
      target.x / std::cos(swing_rad);
  const double x_local = plane_distance - geometry_.boom_pivot_x;
  const double z_local = target.z - geometry_.boom_pivot_z;

  // ---- 铲斗【关节角】模式：FV 归约（照 MATLAB Inverse_kinematics_solution_jointbucket）----
  // 关键：齿尖绝对倾角 = 姿态角 = boom+arm+bucket，求解前未知，不能像姿态角模式那样
  // 直接沿“关节角方向”反推铰接点（那样只有 bucket_len=0 才碰巧正确，齿尖目标会偏数米）。
  // 正确做法：给定铲斗关节角后，arm+bucket 子链的端点距离 FV（大臂铰点 F → 齿尖 V）
  // 由余弦定理固定，于是退化为 boom + 虚拟杆 FV 够到 V 的两连杆问题，再还原 arm 朝向。
  const double bucket_rad = deg_to_rad(bucket_angle_deg);
  // θ_FQV：arm 杆与 bucket 杆在铰点 Q 的内夹角（关节角正负决定补角方向）
  const double theta_FQV =
      (bucket_rad <= 0.0) ? (kPi + bucket_rad) : (kPi - bucket_rad);
  const double FV = std::sqrt(
      geometry_.arm_length * geometry_.arm_length + bucket_len * bucket_len -
      2.0 * std::cos(theta_FQV) * geometry_.arm_length * bucket_len);

  // CV：boom 销轴 C → 齿尖 V 的距离；r：其方向角
  const double CV = std::sqrt(x_local * x_local + z_local * z_local);
  if (CV < 1e-9 || FV < 1e-9) {
    result.message = "degenerate geometry";
    return result;
  }
  const double r = std::atan2(z_local, x_local);

  // 三角形 C-F-V（CF=boom_length, FV, CV）：求 C 处角 ∠FCV 与 F 处角 ∠CFV
  const double cos_FCV = (geometry_.boom_length * geometry_.boom_length +
      CV * CV - FV * FV) / (2.0 * geometry_.boom_length * CV);
  const double cos_CFV = (geometry_.boom_length * geometry_.boom_length +
      FV * FV - CV * CV) / (2.0 * geometry_.boom_length * FV);
  if (cos_FCV < -1.0 || cos_FCV > 1.0 || cos_CFV < -1.0 || cos_CFV > 1.0) {
    result.message = "triangle cosine out of range";
    return result;
  }
  const double theta_FCV = std::acos(clamp_unit(cos_FCV));
  const double theta_CFV = std::acos(clamp_unit(cos_CFV));

  // boom = ∠FCV + r（boom 相对 CV 方向抬高 ∠FCV）
  const double boom_deg = rad_to_deg(theta_FCV + r);

  // θ_VFQ：三角形 F-V-Q（FV, arm_length, bucket_len）在 F 处的角，用于还原 arm
  const double cos_VFQ = (FV * FV +
      geometry_.arm_length * geometry_.arm_length - bucket_len * bucket_len) /
      (2.0 * FV * geometry_.arm_length);
  if (cos_VFQ < -1.0 || cos_VFQ > 1.0) {
    result.message = "triangle cosine out of range";
    return result;
  }
  const double theta_VFQ = std::acos(clamp_unit(cos_VFQ));

  // arm = ∠CFV ± θ_VFQ − π（关节角正负决定 ±，与 MATLAB 分支一致）
  const double arm_rad = (bucket_rad <= 0.0)
                             ? (theta_CFV + theta_VFQ - kPi)
                             : (theta_CFV - theta_VFQ - kPi);
  const double arm_deg = rad_to_deg(arm_rad);
  // bucket_angle 模式：bucket 关节角直接取输入值（非姿态角反推）
  const double bucket_deg = bucket_angle_deg;

  if (!(boom_deg >= limits_.boom_lower && boom_deg <= limits_.boom_upper &&
        arm_deg >= limits_.arm_lower && arm_deg <= limits_.arm_upper &&
        bucket_deg >= limits_.bucket_lower &&
        bucket_deg <= limits_.bucket_upper)) {
    result.message = "joint limits violated: boom=" +
        std::to_string(boom_deg) + " arm=" + std::to_string(arm_deg) +
        " bucket=" + std::to_string(bucket_deg);
    return result;
  }

  result.success = true;
  result.q.swing = deg_to_rad(swing_deg);
  result.q.boom = deg_to_rad(boom_deg);
  result.q.arm = deg_to_rad(arm_deg);
  result.q.bucket = deg_to_rad(bucket_deg);
  result.message = "swing-center IK solved";
  return result;
}

IkResult KinematicsSolver::swing_center_inverse_by_bucket_attitude(
    const SwingBaseIkRequest& request) const {
  IkResult result;
  const Pose3D& target = request.target_pose;
  const double bucket_attitude_deg =
      request.bucket_attitude_deg.value_or(rad_to_deg(target.alpha));
  // 铲斗长度：优先使用覆盖值（0 表示目标点为斗杆-铲斗铰接点）
  const double bucket_len = request.bucket_tooth_length_override.value_or(
      geometry_.bucket_tooth_length);

  // swing 角计算（照 MATLAB calculate_swing）：
  // swing = (atan2d(y, x) + 180) mod 360
  const double swing_rad = std::atan2(target.y - geometry_.boom_pivot_y, target.x);
  double swing_deg = rad_to_deg(swing_rad) + 180.0;
  if (swing_deg > 360.0) swing_deg -= 360.0;
  if (swing_deg < 0.0) swing_deg += 360.0;

  const double plane_distance = std::abs(std::cos(swing_rad)) < 1e-9 ?
      (target.y - geometry_.boom_pivot_y) / std::sin(swing_rad) :
      target.x / std::cos(swing_rad);
  const double x_local = plane_distance - geometry_.boom_pivot_x;
  const double z_local = target.z - geometry_.boom_pivot_z;

  const double tip_rad = deg_to_rad(bucket_attitude_deg);
  const double x3 = x_local - bucket_len * std::cos(tip_rad);
  const double z3 = z_local - bucket_len * std::sin(tip_rad);
  const double l5 = std::sqrt(x_local * x_local + z_local * z_local);
  const double l6 = std::sqrt(x3 * x3 + z3 * z3);
  if (l5 < 1e-9 || l6 < 1e-9) {
    result.message = "degenerate geometry";
    return result;
  }

  const double cos_beta = (l5 * l5 + l6 * l6 - bucket_len * bucket_len) /
      (2.0 * l5 * l6);
  const double cos_alpha = (geometry_.boom_length * geometry_.boom_length +
      l6 * l6 - geometry_.arm_length * geometry_.arm_length) /
      (2.0 * geometry_.boom_length * l6);
  if (cos_beta < -1.0 || cos_beta > 1.0 ||
      cos_alpha < -1.0 || cos_alpha > 1.0) {
    result.message = "triangle cosine out of range";
    return result;
  }

  const double r = rad_to_deg(std::atan2(z_local, x_local));
  const double b = rad_to_deg(std::acos(clamp_unit(cos_beta)));
  const double a = rad_to_deg(std::acos(clamp_unit(cos_alpha)));

  const double boom_deg = r + b + a;
  const double arm_deg = rad_to_deg(std::acos(clamp_unit(
      (geometry_.boom_length * geometry_.boom_length +
       geometry_.arm_length * geometry_.arm_length - l6 * l6) /
      (2.0 * geometry_.boom_length * geometry_.arm_length)))) - 180.0;
  const double bucket_deg = bucket_attitude_deg - boom_deg - arm_deg;

  if (!(boom_deg >= limits_.boom_lower && boom_deg <= limits_.boom_upper &&
        arm_deg >= limits_.arm_lower && arm_deg <= limits_.arm_upper &&
        bucket_deg >= limits_.bucket_lower &&
        bucket_deg <= limits_.bucket_upper)) {
    result.message = "joint limits violated";
    return result;
  }

  result.success = true;
  result.q.swing = deg_to_rad(swing_deg);
  result.q.boom = deg_to_rad(boom_deg);
  result.q.arm = deg_to_rad(arm_deg);
  result.q.bucket = deg_to_rad(bucket_deg);
  result.message = "swing-center IK solved";
  return result;
}

IkResult KinematicsSolver::boom_pivot_inverse_by_bucket_attitude(
    const BoomPivotIkRequest& request) const {
  IkResult result;
  const Pose2D& target = request.target_pose;
  const double bucket_attitude_deg =
      request.bucket_attitude_deg.value_or(rad_to_deg(target.alpha));

  const double x = target.x;
  const double z = target.z;
  const double tip_rad = deg_to_rad(bucket_attitude_deg);
  const double x3 = x - geometry_.bucket_tooth_length * std::cos(tip_rad);
  const double z3 = z - geometry_.bucket_tooth_length * std::sin(tip_rad);
  const double l5 = std::sqrt(x * x + z * z);
  const double l6 = std::sqrt(x3 * x3 + z3 * z3);
  if (l5 < 1e-9 || l6 < 1e-9) {
    result.message = "degenerate geometry";
    return result;
  }

  const double cos_beta = (l5 * l5 + l6 * l6 -
      geometry_.bucket_tooth_length * geometry_.bucket_tooth_length) /
      (2.0 * l5 * l6);
  const double cos_alpha = (geometry_.boom_length * geometry_.boom_length +
      l6 * l6 - geometry_.arm_length * geometry_.arm_length) /
      (2.0 * geometry_.boom_length * l6);
  if (cos_beta < -1.0 || cos_beta > 1.0 ||
      cos_alpha < -1.0 || cos_alpha > 1.0) {
    result.message = "triangle cosine out of range";
    return result;
  }

  const double r = rad_to_deg(std::atan2(z, x));
  const double b = rad_to_deg(std::acos(clamp_unit(cos_beta)));
  const double a = rad_to_deg(std::acos(clamp_unit(cos_alpha)));

  const double boom_deg = r + b + a;
  const double arm_deg = rad_to_deg(std::acos(clamp_unit(
      (geometry_.boom_length * geometry_.boom_length +
       geometry_.arm_length * geometry_.arm_length - l6 * l6) /
      (2.0 * geometry_.boom_length * geometry_.arm_length)))) - 180.0;
  const double bucket_deg = bucket_attitude_deg - boom_deg - arm_deg;

  if (!(boom_deg >= limits_.boom_lower && boom_deg <= limits_.boom_upper &&
        arm_deg >= limits_.arm_lower && arm_deg <= limits_.arm_upper &&
        bucket_deg >= limits_.bucket_lower &&
        bucket_deg <= limits_.bucket_upper)) {
    result.message = "joint limits violated";
    return result;
  }

  result.success = true;
  result.q.boom = deg_to_rad(boom_deg);
  result.q.arm = deg_to_rad(arm_deg);
  result.q.bucket = deg_to_rad(bucket_deg);
  result.message = "boom-pivot IK solved";
  return result;
}

}  // namespace kinematics

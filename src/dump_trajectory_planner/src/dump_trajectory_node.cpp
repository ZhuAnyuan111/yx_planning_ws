#include "dump_trajectory_planner/dump_trajectory_node.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include "dump_trajectory_planner/angle_utils.h"
#include "dump_trajectory_planner/cubic_hermite_interpolator.h"

namespace dump_trajectory_planner {

namespace {
/// 激活值
constexpr double kActivateValue = 4.0;
/// 预校验激活值（/Sys_SUn_FlagUnloadPlan）
constexpr double kPlanActivateValue = 1.0;
/// 段最小时长 (s)
constexpr double kMinSegmentTime = 0.5;

/// 状态机阶段名（可视化状态文本用）
const char* PhaseName(DumpPhase p) {
  switch (p) {
    case DumpPhase::kIdle: return "IDLE";
    case DumpPhase::kPlanNextSegment: return "PLAN_SEG";
    case DumpPhase::kExecutingSegment: return "EXEC_SEG";
    case DumpPhase::kWaitBucketClear: return "GATE_WAIT";
    case DumpPhase::kGateBoost: return "GATE_BOOST";
    case DumpPhase::kDone: return "DONE";
  }
  return "?";
}
}  // namespace

// 角度工具函数统一由 angle_utils.h 提供

// ==================== 构造函数 ====================

DumpTrajectoryNode::DumpTrajectoryNode(ros::NodeHandle& nh,
                                       ros::NodeHandle& pnh)
    : nh_(nh), pnh_(pnh), reporter_(nh), visualizer_(nh, pnh) {
  LoadParams();

  // 构造运动学求解器（参数从 pnh_/kinematics/... 加载）
  solver_ = std::make_unique<kinematics::KinematicsSolver>(pnh_, "kinematics");

  SetupTopics();

  // 定时器常开（autostart）：空闲态持续发布可视化（臂架跟随实时反馈），
  // 执行态驱动状态机；执行期不再 stop，完成后回到空闲可视化
  timer_ = nh_.createTimer(ros::Duration(1.0 / publish_rate_hz_),
                           &DumpTrajectoryNode::TimerCallback, this,
                           /*oneshot=*/false, /*autostart=*/true);

  // 初始完成标志=0（卸载尚未成功完成；语义：1=成功完成，0=其他所有状态）
  reporter_.ReportFinishFlag(0.0);
  // 初始预校验完成标志=0（尚未预校验）
  reporter_.ReportUnloadPlanFinish(0.0f);

  ROS_INFO("[dump_traj] ready (4-WP online-plan mode). publish_rate=%.1fHz, "
           "total_timeout=%.1fs, seg_tols=[%.1f/%.1f,%.1f,%.1f]deg, "
           "seg2_done=[bucket>plan-%.1f OR attitude>=%.1f]deg",
           publish_rate_hz_, total_timeout_sec_,
           seg0_swing_tolerance_deg_, seg0_boom_tolerance_deg_,
           seg1_swing_tolerance_deg_,
           seg2_bucket_tolerance_deg_,
           seg2_bucket_pre_deg_, seg2_attitude_done_deg_);
}

// ==================== 初始化 ====================

void DumpTrajectoryNode::LoadParams() {
  // ---- 可行性检查参数 ----
  feasibility_params_.enable_envelope_prefilter =
      pnh_.param("feasibility/enable_envelope_prefilter", false);
  feasibility_params_.reach_min =
      pnh_.param("feasibility/reach_min", 3.0);
  feasibility_params_.reach_max =
      pnh_.param("feasibility/reach_max", 12.0);
  feasibility_params_.dump_height_min =
      pnh_.param("feasibility/dump_height_min", -2.0);
  feasibility_params_.dump_height_max =
      pnh_.param("feasibility/dump_height_max", 5.5);
  feasibility_params_.bucket_attitude_deg =
      pnh_.param("feasibility/bucket_attitude_deg", -90.0);
  // ---- P0: 姿态角扫描序列（依次尝试，取首个可行解；留空则仅用上面单值）----
  std::vector<double> att_sweep;
  if (pnh_.getParam("feasibility/bucket_attitude_sweep_deg", att_sweep)) {
    feasibility_params_.bucket_attitude_sweep_deg = att_sweep;
  }
  // ---- P0: 关节角二级回退（姿态角全部失败后用固定铲斗关节角兜底）----
  feasibility_params_.enable_joint_angle_fallback =
      pnh_.param("feasibility/enable_joint_angle_fallback", true);
  feasibility_params_.fallback_bucket_angle_deg =
      pnh_.param("feasibility/fallback_bucket_angle_deg", 30.0);

  // ---- 航路点生成参数 ----
  // 注：铲斗姿态角目标（waypoint_params_.bucket_attitude_target_deg）不再单独读取，
  //     统一由 online_plan/bucket_attitude_target_deg 单一真源赋值（见下方 Seg0 段）。
  waypoint_params_.wp4_height_bias =
      pnh_.param("waypoint/wp4_height_bias", 2.5);
  // 卡车框高度偏移：卡车框高度 = truck_center_z - truck_height_offset
  waypoint_params_.truck_height_offset =
      pnh_.param("waypoint/truck_height_offset", 0.5);
  waypoint_params_.wp4_bucket_angle_deg =
      pnh_.param("waypoint/wp4_bucket_angle_deg", 25.0);
  waypoint_params_.p5_arm_cof =
      pnh_.param("waypoint/p5_arm_cof", 0.5);
  waypoint_params_.seg0_boom_vel_dps =
      pnh_.param("waypoint/seg0_boom_vel_dps", 10.0);
  waypoint_params_.swing_vel_dps =
      pnh_.param("waypoint/swing_vel_dps", 15.0);
  waypoint_params_.seg0_arm_vel_dps =
      pnh_.param("waypoint/seg0_arm_vel_dps", 15.0);
  waypoint_params_.unload_boom_vel_dps =
      pnh_.param("waypoint/unload_boom_vel_dps", 8.0);
  waypoint_params_.unload_arm_vel_dps =
      pnh_.param("waypoint/unload_arm_vel_dps", 15.0);
  waypoint_params_.unload_bucket_vel_dps =
      pnh_.param("waypoint/unload_bucket_vel_dps", 50.0);
  waypoint_params_.bucket_limit_lower_deg =
      pnh_.param("waypoint/bucket_limit_lower_deg", -170.0);
  waypoint_params_.bucket_limit_upper_deg =
      pnh_.param("waypoint/bucket_limit_upper_deg", 30.0);

  // ---- WP4 入厢点（回转圆策略）----
  waypoint_params_.truck_box_length =
      pnh_.param("waypoint/truck_box_length", 5.0);
  waypoint_params_.truck_box_width =
      pnh_.param("waypoint/truck_box_width", 2.6);
  waypoint_params_.wp4_R_coff =
      pnh_.param("waypoint/wp4_R_coff", 0.4);

  // ---- 铲斗宽度碰撞（配置空间外扩：卡车框按 0.5·bucket_width + clearance 膨胀）----
  waypoint_params_.bucket_width =
      pnh_.param("waypoint/bucket_width", 2.0);
  waypoint_params_.bucket_wall_clearance =
      pnh_.param("waypoint/bucket_wall_clearance", 0.1);

  // ---- 全局 ----
  publish_rate_hz_ = pnh_.param("publish_rate", 10.0);
  total_timeout_sec_ = pnh_.param("total_timeout_sec", 30.0);

  // ---- 在线规划参数（3 段）----
  seg0_swing_tolerance_deg_ = pnh_.param("online_plan/seg0_swing_deg", 5.0);
  seg0_boom_tolerance_deg_ = pnh_.param("online_plan/seg0_boom_deg", 5.0);
  seg0_height_gate_ = pnh_.param("online_plan/seg0_height_gate", true);
  seg0_phase2_gate_grace_sec_ =
      pnh_.param("online_plan/seg0_phase2_gate_grace_sec", 2.0);
  seg1_swing_tolerance_deg_ = pnh_.param("online_plan/seg1_swing_deg", 5.0);
  seg2_bucket_tolerance_deg_ = pnh_.param("online_plan/seg2_bucket_deg", 20.0);
  seg2_bucket_pre_deg_ = pnh_.param("online_plan/seg2_bucket_pre_deg", 5.0);
  seg2_attitude_done_deg_ = pnh_.param("online_plan/seg2_attitude_done_deg", -60.0);
  segment_timeout_factor_ = pnh_.param("online_plan/segment_timeout_factor", 2.0);
  segment_confirm_frames_ = pnh_.param("online_plan/segment_confirm_frames", 3);
  seg0_confirm_frames_ = pnh_.param("online_plan/seg0_confirm_frames", 8);
  bucket_clear_margin_m_ = pnh_.param("online_plan/bucket_clear_margin_m", 0.5);
  bucket_clear_seg_idx_ = pnh_.param("online_plan/bucket_clear_seg_idx", 0);
  offline_seq_dt_sec_ = pnh_.param("offline_plan/seq_dt_sec", 0.01);
  gate_timeout_sec_ = pnh_.param("online_plan/gate_timeout_sec", 4.0);
  gate_boost_boom_deg_ = pnh_.param("online_plan/gate_boost_boom_deg", 3.0);
  gate_boost_tolerance_deg_ =
      pnh_.param("online_plan/gate_boost_tolerance_deg", 1.0);
  gate_max_boost_count_ = pnh_.param("online_plan/gate_max_boost_count", 6);
  waypoint_clamp_abort_deg_ =
      pnh_.param("online_plan/waypoint_clamp_abort_deg", 5.0);

  // ---- Seg0 两阶段策略参数 ----
  seg0_switch_threshold_deg_ =
      pnh_.param("online_plan/seg0_switch_threshold_deg", 3.0);
  bucket_attitude_target_deg_ =
      pnh_.param("online_plan/bucket_attitude_target_deg", -180.0);
  // 单一真源：航路点生成侧的姿态角目标直接复用同一参数（不再单独配置）
  waypoint_params_.bucket_attitude_target_deg = bucket_attitude_target_deg_;
  seg0_phase1_swing_dps_ =
      pnh_.param("online_plan/seg0_phase1_swing_dps", 15.0);
  seg0_min_step_factor_ =
      pnh_.param("online_plan/seg0_min_step_factor", 2.0);
  seg0_swing_offset_deg_ =
      pnh_.param("online_plan/seg0_swing_offset_deg", 15.0);
  seg0_boom_pchip_start_cof_ =
      std::clamp(static_cast<double>(
                     pnh_.param("online_plan/seg0_boom_pchip_start_cof", 0.5)),
                 0.0, 1.0);
  seg0_boom_pchip_threshold_deg_ =
      pnh_.param("online_plan/seg0_boom_pchip_threshold_deg", 8.0);
  seg0_boom_pchip_timeout_sec_ =
      pnh_.param("online_plan/seg0_boom_pchip_timeout_sec", 3.0);

  // ---- Seg0 斗杆条件打出（arm deploy）----
  seg0_arm_deploy_enable_ =
      pnh_.param("online_plan/seg0_arm_deploy_enable", true);
  seg0_arm_deploy_dps_ =
      pnh_.param("online_plan/seg0_arm_deploy_dps", 18.0);
  seg0_arm_deploy_path_samples_ =
      pnh_.param("online_plan/seg0_arm_deploy_path_samples", 12);
  seg0_arm_deploy_on_boom_arrived_ =
      pnh_.param("online_plan/seg0_arm_deploy_on_boom_arrived", true);
  seg0_boom_soon_deg_ = pnh_.param("online_plan/seg0_boom_soon_deg", 8.0);
  seg0_arm_deploy_radius_exempt_ =
      pnh_.param("online_plan/seg0_arm_deploy_radius_exempt", true);

  // ---- 铲斗条件开斗（bucket conditional open）----
  bucket_open_enable_ =
      pnh_.param("online_plan/bucket_open_enable", true);
  bucket_open_swing_thr_deg_ =
      pnh_.param("online_plan/bucket_open_swing_thr_deg", 8.0);
  bucket_open_dps_ =
      pnh_.param("online_plan/bucket_open_dps", 25.0);

  // ---- 动态卸载点选取 ----
  unload_selector_enable_ =
      pnh_.param("online_plan/unload_selector_enable", true);
  unload_candidates_count_ =
      pnh_.param("online_plan/unload_candidates_count", 21);
  unload_bucket_far_count_ =
      pnh_.param("online_plan/unload_bucket_far_count", 3);
  unload_bucket_mid_count_ =
      pnh_.param("online_plan/unload_bucket_mid_count", 3);
  unload_bucket_near_count_ =
      pnh_.param("online_plan/unload_bucket_near_count", 2);
  // 候选生成：方向解耦 + 外伸距离参数化（近/远点只用于算航向）
  unload_extension_m_ =
      pnh_.param("online_plan/unload_extension_m", 2.2);
  unload_extension_inset_m_ =
      pnh_.param("online_plan/unload_extension_inset_m", 0.3);
  candidate_far_dense_exp_ =
      pnh_.param("online_plan/candidate_far_dense_exp", 2.5);
}

void DumpTrajectoryNode::SetupTopics() {
  sub_activate_ = nh_.subscribe("/Sys_SeqAction", 1,
                                &DumpTrajectoryNode::ActivateCallback, this);
  sub_plan_unload_point_ = nh_.subscribe(
      "/Sys_SUn_FlagUnloadPlan", 1,
      &DumpTrajectoryNode::PlanUnloadPointCallback, this);
  sub_truck_pose_ = nh_.subscribe(
      "/truck_center_unloadpoint", 1,
      &DumpTrajectoryNode::TruckPoseCallback, this);
  sub_truck_pose_far_ = nh_.subscribe(
      "/truck_center_unloadpoint_2", 1,
      &DumpTrajectoryNode::TruckPoseFarCallback, this);
  sub_truck_rtk_ = nh_.subscribe(
      "/truck_center_point", 1,
      &DumpTrajectoryNode::TruckRtkHeadingCallback, this);
  sub_bucket_number_ = nh_.subscribe(
      "/Sys_SUn_BucketNumber", 1,
      &DumpTrajectoryNode::BucketNumberCallback, this);
  sub_joints_angle_ = nh_.subscribe(
      "/joints_angle", 1,
      &DumpTrajectoryNode::JointsAngleCallback, this);
  sub_swing_ = nh_.subscribe(
      "/heading2swing_topic", 1,
      &DumpTrajectoryNode::SwingCallback, this);

  // 输出：仅执行指令流，状态/统计/适配类话题统一由 StatusReporter 发布
  pub_trajectory_ = nh_.advertise<geometry_msgs::Pose>(
      "/RefDeviceTraj_Unload", 1);
  // 离线轨迹序列（适配原程序节点，latched 便于后启动订阅者读取）
  pub_unload_seq_ = nh_.advertise<std_msgs::Float32MultiArray>(
      "/Sys_RUn_UnloadPointSequence", 1, true);
}

// ==================== 订阅回调 ====================

void DumpTrajectoryNode::TruckPoseCallback(
    const geometry_msgs::Quaternion::ConstPtr& msg) {
  // x/y/z = 卡车中心（近点）坐标（base/下车体系, m）；w = RTK方位角 α (deg, 北0顺时针)
  // 卡车航向优先由「近点→远点」连线决定（见 RecomputeTruckYaw），
  // 远点未收到时回退 RTK 换算 β = (360 − α) mod 360。
  const bool first_recv = !truck_pose_valid_;
  truck_pose_.center_x = msg->x;
  truck_pose_.center_y = msg->y;
  truck_pose_.center_z = msg->z;      // RTK 高度，用于计算卡车框高度
  // 注意：RTK 航向角 α 不再取自本话题的 w（实测 w 常为 1、非航向角），
  // 改由专用话题 /truck_center_point 的 w 提供（见 TruckRtkHeadingCallback）。
  truck_pose_valid_ = true;

  // 卸载点取卡车中心 x/y，z 直接用 RTK 高度（卸载点高度 = truck_center_unloadpoint.z）
  unload_point_ = {msg->x, msg->y, msg->z};
  unload_valid_ = true;

  // 航向：若远点已到则用近点→远点连线，否则回退 RTK α
  RecomputeTruckYaw();

  // 仅首次到达打印一次（该话题高频发布，避免每帧刷屏）
  if (first_recv) {
    ROS_INFO("[dump_traj] truck near point received: (%.2f, %.2f, %.2f) m, "
             "rtk_heading=%.2f deg -> yaw_base=%.2f deg (%s)",
             truck_pose_.center_x, truck_pose_.center_y, truck_pose_.center_z,
             truck_pose_.rtk_heading_deg, Rad2Deg(truck_pose_.yaw_rad),
             truck_yaw_from_line_ ? "near->far line" : "RTK alpha fallback");
  }
}

void DumpTrajectoryNode::TruckPoseFarCallback(
    const geometry_msgs::Quaternion::ConstPtr& msg) {
  // 卡车远点（x/y 有效且为 base/下车体系坐标，w 不使用）
  const bool first_recv = !unload_far_valid_;
  unload_point_far_ = {msg->x, msg->y, 0.0};
  unload_far_valid_ = true;

  // 远点到达后，若近点已知则用连线方向刷新卡车航向
  if (truck_pose_valid_) {
    RecomputeTruckYaw();
  }

  // 仅首次到达打印一次（该话题高频发布，避免每帧刷屏）
  if (first_recv) {
    ROS_INFO("[dump_traj] truck far point received: (%.2f, %.2f) m "
             "(dynamic unload selector %s; yaw source -> %s, yaw_base=%.2f deg)",
             unload_point_far_.x, unload_point_far_.y,
             unload_selector_enable_ ? "enabled" : "disabled",
             truck_yaw_from_line_ ? "near->far line" : "RTK alpha fallback",
             Rad2Deg(truck_pose_.yaw_rad));
  }
}

void DumpTrajectoryNode::TruckRtkHeadingCallback(
    const geometry_msgs::Quaternion::ConstPtr& msg) {
  // /truck_center_point：四元数，w = 卡车 RTK 航向角 α (deg)
  truck_pose_.rtk_heading_deg = msg->w;
  rtk_heading_valid_ = true;
  if (truck_pose_valid_) RecomputeTruckYaw();
}

/// 重算卡车航向：优先「近点→远点」连线方向，远点无效/两点重合时回退 RTK α。
/// 具体数学下沉到工具层 ComputeTruckHeadingBetaDeg（纯 C++、可离线单测）。
void DumpTrajectoryNode::RecomputeTruckYaw() {
  bool from_line = false;
  const double beta_deg = ComputeTruckHeadingBetaDeg(
      truck_pose_.center_x, truck_pose_.center_y,
      unload_point_far_.x, unload_point_far_.y,
      unload_far_valid_, truck_pose_.rtk_heading_deg, &from_line);
  truck_yaw_from_line_ = from_line;
  truck_pose_.yaw_rad = Deg2Rad(beta_deg);

  // 对比打印：RTK 航向角换算 β 与 近→远连线 β，便于人工核对两种算法一致性
  auto norm360 = [](double d) {
    d = std::fmod(d, 360.0);
    if (d < 0.0) d += 360.0;
    return d;
  };
  const double beta_rtk = norm360(360.0 - truck_pose_.rtk_heading_deg);
  double beta_line = -1.0;
  bool line_ok = false;
  if (unload_far_valid_) {
    const double dx = unload_point_far_.x - truck_pose_.center_x;
    const double dy = unload_point_far_.y - truck_pose_.center_y;
    if (std::abs(dx) > 1e-6 || std::abs(dy) > 1e-6) {
      beta_line = norm360(Rad2Deg(std::atan2(dy, dx)));
      line_ok = true;
    }
  }
  double diff = -1.0;
  if (line_ok && rtk_heading_valid_) {
    diff = std::fabs(beta_rtk - beta_line);
    if (diff > 180.0) diff = 360.0 - diff;
  }
  ROS_INFO_THROTTLE(2.0,
      "[dump_traj][heading对比] RTK β=%.1f°(α=%.1f valid=%d) | 连线 β=%.1f°(ok=%d) "
      "| 差=%.1f° | 采用 β=%.1f°(%s)",
      beta_rtk, truck_pose_.rtk_heading_deg, static_cast<int>(rtk_heading_valid_),
      line_ok ? beta_line : -1.0, static_cast<int>(line_ok),
      diff >= 0.0 ? diff : -1.0, beta_deg, from_line ? "连线" : "RTK");
}

void DumpTrajectoryNode::BucketNumberCallback(
    const std_msgs::Float64::ConstPtr& msg) {
  const int new_bn = static_cast<int>(msg->data);
  // 仅在首次到达或斗数变化时打印（离散事件，驱动动态卸载点选取），避免每帧刷屏
  if (!bucket_number_valid_ || new_bn != bucket_number_) {
    ROS_INFO("[dump_traj] bucket number: %d -> %d", bucket_number_, new_bn);
  }
  bucket_number_ = new_bn;
  bucket_number_valid_ = true;
}

void DumpTrajectoryNode::JointsAngleCallback(
    const geometry_msgs::Quaternion::ConstPtr& msg) {
  // x/y/z = boom/arm/bucket 单位 deg，转 rad 存 JointState
  current_joint_.boom = Deg2Rad(msg->x);
  current_joint_.arm = Deg2Rad(msg->y);
  current_joint_.bucket = Deg2Rad(msg->z);
  joints_valid_ = true;

  // 更新 boom/arm/bucket 历史缓存（swing 分量由独立历史维护）
  vel_estimator_.PushJoints(ros::Time::now().toSec(), current_joint_);

  // 臂架关节变化影响齿尖位置 → FK 重算并上报
  UpdateBucketPos();
}

void DumpTrajectoryNode::SwingCallback(
    const std_msgs::Float32::ConstPtr& msg) {
  // data = swing 单位 deg
  current_joint_.swing = Deg2Rad(static_cast<double>(msg->data));
  swing_valid_ = true;

  // swing 独立历史（与 joints 话题频率无关，各自时间戳）
  vel_estimator_.PushSwing(ros::Time::now().toSec(), current_joint_.swing);

  // 实时转发为 /Swing_topic（deg 原值，保持下游协议兼容）
  reporter_.ReportSwingForward(static_cast<double>(msg->data));

  // swing 变化影响齿尖 x/y → FK 重算并上报
  UpdateBucketPos();
}

void DumpTrajectoryNode::UpdateBucketPos() {
  if (!swing_valid_ || !joints_valid_) return;  // FK 需全部 4 关节角
  const auto pose = solver_->swing_center_forward(current_joint_);
  bucket_height_ = pose.z;
  bucket_pos_valid_ = true;

  reporter_.ReportBucketPos(pose.x, pose.y, pose.z);
}

// ==================== 动态卸载点选取 ====================

bool DumpTrajectoryNode::SelectUnloadPoint(FeasibilityResult& fr) {
  // 前置条件：近点（卡车中心）有效即可。远点只用于算航向（连线优先），
  // 无远点时航向回退 RTK（见 RecomputeTruckYaw），单点模式同样生成候选。
  if (!unload_valid_) return false;

  // 外伸距离 clamp 到车厢框内：extension ≤ L/2 − inset（候选沿纵轴、横向在中心线）
  const double half_len = 0.5 * waypoint_params_.truck_box_length;
  const double ext_max = std::max(0.0, half_len - unload_extension_inset_m_);
  const double extension = std::min(std::max(0.0, unload_extension_m_), ext_max);

  // 生成候选点：中心 + 航向 × 外伸距离，index 0 = 远端，index count-1 = 中心（由远及近）
  const std::vector<Point3> cand_pts = GenerateUnloadCandidates(
      truck_pose_.center_x, truck_pose_.center_y, truck_pose_.center_z,
      truck_pose_.yaw_rad, extension, unload_candidates_count_,
      candidate_far_dense_exp_);
  const int n = static_cast<int>(cand_pts.size());
  if (n == 0) {
    ROS_WARN("[dump_traj] no candidate generated (count=%d)",
             unload_candidates_count_);
    return false;
  }
  ROS_INFO("[dump_traj] candidate generation: center=(%.2f,%.2f) yaw=%.2f deg (%s) "
           "extension=%.2fm (clamp<=%.2f) count=%d exp=%.2f",
           truck_pose_.center_x, truck_pose_.center_y,
           Rad2Deg(truck_pose_.yaw_rad),
           truck_yaw_from_line_ ? "near->far line" : "RTK alpha fallback",
           extension, ext_max, n, candidate_far_dense_exp_);

  struct Candidate {
    Point3 point;
    FeasibilityResult result;
  };
  std::vector<Candidate> candidates(n);
  unload_cand_viz_ = UnloadCandidateViz{};  // 重置可视化缓存
  unload_cand_viz_.points.reserve(n);
  unload_cand_viz_.reachable.reserve(n);
  for (int i = 0; i < n; ++i) {
    candidates[i].point = cand_pts[i];  // z 已 = 中心 RTK 高度
    unload_cand_viz_.points.push_back(candidates[i].point);
  }

  // 逐候选验证可达性（由远及近）
  int feasible_count = 0;
  for (int i = 0; i < n; ++i) {
    candidates[i].result =
        CheckReachable(candidates[i].point, feasibility_params_, *solver_);
    if (candidates[i].result.reachable) ++feasible_count;
    unload_cand_viz_.reachable.push_back(candidates[i].result.reachable ? 1 : 0);
  }
  // 候选分布可视化（即便全不可达也发布，便于诊断可达域边界）
  unload_cand_viz_.valid = true;
  if (feasible_count == 0) {
    ROS_WARN("[dump_traj] no feasible candidate among %d points "
             "(shared z=%.2f m | near=(%.2f,%.2f) far=(%.2f,%.2f))",
             n, unload_point_.z, unload_point_.x, unload_point_.y,
             unload_point_far_.x, unload_point_far_.y);
    return false;
  }

  // 可达区域：最远可达(index 最小)、最近可达(index 最大)、中间
  int far_idx = -1, near_idx = -1;
  for (int i = 0; i < n; ++i) {
    if (candidates[i].result.reachable) {
      if (far_idx < 0) far_idx = i;   // 由远及近，首个可达即最远
      near_idx = i;                    // 最后一个可达即最近
    }
  }
  const int mid_idx = (far_idx + near_idx) / 2;
  // 中间点若不可达，向最近可达点靠拢
  int mid_feasible = mid_idx;
  if (!candidates[mid_feasible].result.reachable) {
    // 在 [far_idx, near_idx] 范围内找距 mid_idx 最近的可达点
    int best_dist = n;
    for (int i = far_idx; i <= near_idx; ++i) {
      if (candidates[i].result.reachable &&
          std::abs(i - mid_idx) < best_dist) {
        best_dist = std::abs(i - mid_idx);
        mid_feasible = i;
      }
    }
  }

  ROS_INFO("[dump_traj] candidates: %d/%d feasible, far=#%d(%.2f,%.2f) "
           "mid=#%d(%.2f,%.2f) near=#%d(%.2f,%.2f)",
           feasible_count, n,
           far_idx, candidates[far_idx].point.x, candidates[far_idx].point.y,
           mid_feasible, candidates[mid_feasible].point.x,
           candidates[mid_feasible].point.y,
           near_idx, candidates[near_idx].point.x, candidates[near_idx].point.y);

  unload_cand_viz_.far_idx = far_idx;
  unload_cand_viz_.mid_idx = mid_feasible;
  unload_cand_viz_.near_idx = near_idx;

  // 按斗数选取：前 far_count 斗→最远，中间 mid_count 斗→中间，
  // 后 near_count 斗→最近，超出→中间
  const int bn = bucket_number_valid_ ? bucket_number_ : 0;
  int selected_idx;
  const char* selected_label;
  if (bn >= 1 && bn <= unload_bucket_far_count_) {
    selected_idx = far_idx;
    selected_label = "far";
  } else if (bn > unload_bucket_far_count_ &&
             bn <= unload_bucket_far_count_ + unload_bucket_mid_count_) {
    selected_idx = mid_feasible;
    selected_label = "mid";
  } else if (bn > unload_bucket_far_count_ + unload_bucket_mid_count_ &&
             bn <= unload_bucket_far_count_ + unload_bucket_mid_count_ +
                       unload_bucket_near_count_) {
    selected_idx = near_idx;
    selected_label = "near";
  } else {
    selected_idx = mid_feasible;
    selected_label = "mid(default)";
  }

  unload_point_ = candidates[selected_idx].point;
  fr = candidates[selected_idx].result;
  unload_cand_viz_.selected_idx = selected_idx;
  ROS_INFO("[dump_traj] bucket #%d -> selected %s point #%d (%.2f, %.2f)",
           bn, selected_label, selected_idx,
           unload_point_.x, unload_point_.y);
  return true;
}

// ==================== 激活 ====================

void DumpTrajectoryNode::ActivateCallback(
    const std_msgs::Float64::ConstPtr& msg) {
  if (msg->data != kActivateValue) {
    if (phase_ == DumpPhase::kDone) {
      // 卸载成功完成后跳出卸载阶段：完成标志重置为 0，回到空闲
      reporter_.ReportFinishFlag(0.0);
      phase_ = DumpPhase::kIdle;
      ROS_INFO("[dump_traj] unload stage exited, finish flag reset to 0");
    } else if (phase_ != DumpPhase::kIdle) {
      StopExecution();
    }
    return;
  }

  if (phase_ != DumpPhase::kIdle && phase_ != DumpPhase::kDone) return;

  ROS_INFO("[dump_traj] activation received (Sys_SeqAction=4)");
  last_plan_trigger_ = "ACTIVATE";

  // 打印矿卡信息
  ROS_INFO("[dump_traj] truck info: center=(%.2f, %.2f, %.2f) m, rtk_heading=%.2f deg, "
           "yaw_base=%.2f deg, box=%.2fx%.2f m",
           truck_pose_.center_x, truck_pose_.center_y, truck_pose_.center_z,
           truck_pose_.rtk_heading_deg, Rad2Deg(truck_pose_.yaw_rad),
           waypoint_params_.truck_box_length, waypoint_params_.truck_box_width);

  if (!PlanWaypoints()) return;

  // 初始化执行状态
  execution_start_time_ = ros::Time::now();
  current_seg_idx_ = 0;
  gate_boost_count_ = 0;
  phase_ = DumpPhase::kPlanNextSegment;
  timer_.start();
  reporter_.ReportFinishFlag(0.0);  // 进入执行：完成标志=0
  reporter_.ReportPulse(true, true);  // error_code=0 校验全部通过
}

// ==================== 预校验 / 航路点规划 ====================

bool DumpTrajectoryNode::PlanWaypoints() {
  if (!CheckInputsValid()) return false;

  // 动态卸载点选取：启用即生成候选（中心+航向+外伸距离）按斗数选取；
  // 远点只用于算航向，无远点时回退 RTK 航向，单点模式同样可选取。
  FeasibilityResult fr;
  bool use_dynamic = false;
  unload_cand_viz_ = UnloadCandidateViz{};  // 每次规划从干净状态开始
  if (unload_selector_enable_) {
    use_dynamic = SelectUnloadPoint(fr);
    if (!use_dynamic) {
      ROS_INFO("[dump_traj] dynamic selection unavailable, "
               "fallback to original point");
    }
  }
  if (!use_dynamic) {
    // 单点模式（未启用 / 未收到远点 / 选取失败回退）
    fr = CheckReachable(unload_point_, feasibility_params_, *solver_);
  }
  // 发布卸载点校验结果（latched，上位机据此判断是否换点重试）
  reporter_.ReportFeasible(fr.reachable);
  if (!fr.reachable) {
    ROS_WARN("[dump_traj] unload point not reachable: %s | point=(%.2f, %.2f, %.2f)",
             fr.reason.c_str(), unload_point_.x, unload_point_.y, unload_point_.z);
    reporter_.ReportPulse(false, false);  // error_code=1 卡车位置无法卸载
    return false;
  }
  ROS_INFO("[dump_traj] unload point (%.2f, %.2f, %.2f) reachable [%s], "
           "unload_joint(deg) swing=%.2f boom=%.2f arm=%.2f bkt=%.2f",
           unload_point_.x, unload_point_.y, unload_point_.z,
           fr.used_joint_angle_fallback
               ? "joint-angle fallback"
               : ("attitude=" + std::to_string(fr.solved_attitude_deg) + "deg").c_str(),
           Rad2Deg(fr.unload_joint.swing), Rad2Deg(fr.unload_joint.boom),
           Rad2Deg(fr.unload_joint.arm), Rad2Deg(fr.unload_joint.bucket));

  // 生成航路点（只生成 WP1-WP6，不做全轨迹插值）
  const auto wpts = GenerateDumpWaypoints(current_joint_, fr.unload_joint,
                                           unload_point_, truck_pose_,
                                           *solver_, waypoint_params_);
  if (!wpts.success) {
    // WP4 航路点可达性失败（当前生成器唯一失败源即 WP4 IK）→ error_flag=false
    ROS_WARN("[dump_traj] generate waypoints failed: %s", wpts.message.c_str());
    reporter_.ReportPulse(true, false);  // error_code=2 轨迹规划失败
    return false;
  }

  // 打印航路点（deg）
  for (size_t i = 0; i < wpts.waypoints.size(); ++i) {
    const auto& wp = wpts.waypoints[i];
    ROS_INFO("[dump_traj] WP%zu: swing=%.2f boom=%.2f arm=%.2f bucket=%.2f (deg), t=%.2fs",
             i + 1, Rad2Deg(wp.swing), Rad2Deg(wp.boom),
             Rad2Deg(wp.arm), Rad2Deg(wp.bucket), wpts.t_array[i]);
  }

  // WP4 boom clamp 提示：入厢点 boom 被抬升到卸载点 boom（入厢后不再有动臂提升）
  if (wpts.waypoints.size() >= 4) {
    const double bo4 = Rad2Deg(wpts.waypoints[1].boom);
    const double bo_unl = Rad2Deg(fr.unload_joint.boom);
    if (std::abs(bo4 - bo_unl) < 0.01) {
      ROS_INFO("[dump_traj] WP4 boom clamped to unload boom (%.2f deg), "
               "no boom lift inside truck", bo4);
    }
  }

  // 缓存航路点并展开 swing 角度（处理 0°/360° 边界）
  waypoints_ = wpts.waypoints;
  UnwrapSwingSequence(waypoints_);
  total_segments_ = static_cast<int>(waypoints_.size()) - 1;

  // 校验航路点关节限位（超限 clamp；修正量超阈值则判定上游不可信，终止）
  if (!ValidateWaypointsJointLimits()) {
    ROS_WARN("[dump_traj] waypoint clamp fix exceeds threshold (%.1f deg), abort",
             waypoint_clamp_abort_deg_);
    waypoints_.clear();
    reporter_.ReportPulse(true, false);  // 限位校验失败归入 error_code=2
    return false;
  }

  // 航路点已定稿（含 clamp 修正）→ 发布统计量：动臂最大角度 / 齿尖最高 z
  {
    double max_boom_deg = -1e9;
    double max_z = -1e9;
    for (const auto& q : waypoints_) {
      max_boom_deg = std::max(max_boom_deg, Rad2Deg(q.boom));
      max_z = std::max(max_z, solver_->swing_center_forward(q).z);
    }
    reporter_.ReportWaypointStats(max_boom_deg, max_z);
    ROS_INFO("[dump_traj] waypoint stats: max_boom=%.1f deg, max_z=%.2f m",
             max_boom_deg, max_z);
  }

  // 发布卸载终点关节角（WP6，latched）：供上位机/下游获取卸载点信息
  {
    const auto& wp_end = waypoints_.back();
    reporter_.ReportUnloadEndAngle(WrapTo360Deg(Rad2Deg(wp_end.swing)),
                                   Rad2Deg(wp_end.boom),
                                   Rad2Deg(wp_end.arm),
                                   Rad2Deg(wp_end.bucket));
  }

  // 计算各段预期时长（从 t_array 差分得出）
  segment_times_.clear();
  for (int i = 0; i < total_segments_; ++i) {
    double dt = wpts.t_array[i + 1] - wpts.t_array[i];
    segment_times_.push_back(std::max(dt, kMinSegmentTime));
  }

  // 计算各航路点目标切线（用于段间平滑过渡，依赖 segment_times_）
  ComputeWaypointTangents();

  ROS_INFO("[dump_traj] waypoints generated (4-WP online-plan mode):");
  for (size_t i = 0; i < waypoints_.size(); ++i) {
    const auto& q = waypoints_[i];
    ROS_INFO("[dump_traj]   WP%zu t=%.2f  swing=%.2f boom=%.2f arm=%.2f bkt=%.2f",
             i + 1, wpts.t_array[i],
             Rad2Deg(q.swing), Rad2Deg(q.boom), Rad2Deg(q.arm),
             Rad2Deg(q.bucket));
  }

  // 可视化：卡车场景 + 规划结果（预校验/激活时发布一次，供 RViz 联调）
  visualizer_.PublishTruckScene(truck_pose_, waypoint_params_.truck_box_length,
                                waypoint_params_.truck_box_width,
                                TruckTopHeight(),
                                TruckTopHeight() + bucket_clear_margin_m_,
                                unload_point_);
  visualizer_.PublishPlan(waypoints_, current_joint_, fr.unload_joint,
                          unload_point_, truck_pose_, waypoint_params_,
                          *solver_);
  visualizer_.PublishUnloadCandidates(unload_cand_viz_);

  // 记录本次规划溯源（触发源 / WP1 快照 / 回转圆中间量），供调试图层与状态文本使用
  last_plan_time_ = ros::Time::now();
  last_plan_wp1_joint_ = current_joint_;
  last_entry_dbg_ = wpts.entry_dbg;
  PlanDebugInfo dbg_info;
  dbg_info.trigger = last_plan_trigger_.empty() ? "UNKNOWN" : last_plan_trigger_;
  dbg_info.plan_time = last_plan_time_;
  dbg_info.wp1_joint = last_plan_wp1_joint_;
  // 入厢点航路点（内部 WP4 = 下标 1），与 PublishPlan 画的 WP2 同源（均为 waypoints_[1]）；
  // 调试层据此 FK 出齿尖，与 entry(铰接点) 并排显示，说明二者是同一铲斗两端。
  if (waypoints_.size() > 1) {
    dbg_info.wp4_joint = waypoints_[1];
    dbg_info.has_wp4 = true;
  }
  dbg_info.entry = last_entry_dbg_;
  visualizer_.PublishDebug(dbg_info, unload_point_, truck_pose_,
                           waypoint_params_, *solver_);
  return true;
}

void DumpTrajectoryNode::PlanUnloadPointCallback(
    const std_msgs::Float64::ConstPtr& msg) {
  if (msg->data != kPlanActivateValue) return;
  // 执行中忽略预校验（保护正在执行的航路点缓存不被覆盖）
  if (phase_ != DumpPhase::kIdle && phase_ != DumpPhase::kDone) return;

  ROS_INFO("[dump_traj] unload plan request received (Sys_SUn_FlagUnloadPlan=1)");
  last_plan_trigger_ = "PRECHECK";
  const bool ok = PlanWaypoints();
  reporter_.ReportUnloadPlanFinish(ok ? 1.0f : 0.0f);
  ROS_INFO("[dump_traj] unload plan finish flag = %.0f", ok ? 1.0f : 0.0f);
  if (ok) PublishOfflineSequence();  // 计算成功→发布离线轨迹序列（适配原程序）
}

void DumpTrajectoryNode::PublishOfflineSequence() {
  if (waypoints_.size() < 2 || wp_tangents_.size() != waypoints_.size()) {
    ROS_WARN("[dump_traj] offline sequence skipped: waypoints/tangents not ready");
    return;
  }
  constexpr int kRows = 2000;
  constexpr int kCols = 5;
  const int traj_rows = kRows - 1;  // row1..row1999 为轨迹行（row0=成功标志）
  const double dt = offline_seq_dt_sec_;

  // 逐段 PCHIP 采样拼接（段间衔接点去重），记录每点所属段索引
  std::vector<kinematics::JointState> pts;
  std::vector<int> seg_of;
  const int n_seg = static_cast<int>(waypoints_.size()) - 1;
  for (int seg = 0; seg < n_seg; ++seg) {
    const double dur = (seg < static_cast<int>(segment_times_.size()))
                           ? segment_times_[seg]
                           : 1.0;
    auto seg_pts = InterpolateSegmentWithTangents(
        waypoints_[seg], waypoints_[seg + 1], wp_tangents_[seg],
        wp_tangents_[seg + 1], dur, dt);
    for (size_t i = 0; i < seg_pts.size(); ++i) {
      if (seg > 0 && i == 0) continue;  // 段间衔接点去重
      pts.push_back(seg_pts[i]);
      seg_of.push_back(seg);
    }
  }
  if (pts.empty()) return;
  if (static_cast<int>(pts.size()) > traj_rows) {
    ROS_WARN("[dump_traj] offline sequence truncated: %zu pts > %d rows (dt=%.3fs)",
             pts.size(), traj_rows, dt);
    pts.resize(traj_rows);
    seg_of.resize(traj_rows);
  }
  // 实际时长插值后不足补末点（填充到 traj_rows）
  const kinematics::JointState last_q = pts.back();
  const int last_seg = seg_of.back();
  while (static_cast<int>(pts.size()) < traj_rows) {
    pts.push_back(last_q);
    seg_of.push_back(last_seg);
  }

  // 组装 2000x5，列优先 reshape 成一维：data[row + kRows*col]
  std_msgs::Float32MultiArray msg;
  msg.data.assign(static_cast<size_t>(kRows) * kCols, 0.0f);
  for (int c = 0; c < kCols; ++c) msg.data[kRows * c] = 1.0f;  // row0 成功标志全1
  for (int r = 0; r < traj_rows; ++r) {
    const auto& q = pts[r];
    msg.data[(r + 1) + kRows * 0] = static_cast<float>(Rad2Deg(q.swing));
    msg.data[(r + 1) + kRows * 1] = static_cast<float>(Rad2Deg(q.boom));
    msg.data[(r + 1) + kRows * 2] = static_cast<float>(Rad2Deg(q.arm));
    msg.data[(r + 1) + kRows * 3] = static_cast<float>(Rad2Deg(q.bucket));
    msg.data[(r + 1) + kRows * 4] = static_cast<float>(seg_of[r]);  // 段标志
  }
  msg.layout.dim.resize(2);
  msg.layout.dim[0].label = "rows";
  msg.layout.dim[0].size = kRows;
  msg.layout.dim[0].stride = kRows * kCols;
  msg.layout.dim[1].label = "cols";
  msg.layout.dim[1].size = kCols;
  msg.layout.dim[1].stride = kCols;
  pub_unload_seq_.publish(msg);
  ROS_INFO("[dump_traj] offline sequence published: %dx%d, traj_pts=%zu, dt=%.3fs",
           kRows, kCols, pts.size(), dt);
}

// ==================== 定时器 ====================

void DumpTrajectoryNode::TimerCallback(const ros::TimerEvent& /*event*/) {
  // 可视化状态文本（随定时器高频刷新，联调时直观查看状态机）
  {
    char status_buf[420];
    const double plan_age =
        last_plan_time_.isZero()
            ? -1.0
            : (ros::Time::now() - last_plan_time_).toSec();
    const EntryPointDebug& ed = last_entry_dbg_;
    snprintf(status_buf, sizeof(status_buf),
             "phase=%s  seg=%d/%d  boost=%d/%d\n"
             "bkt_z=%.2f (need>%.2f)\n"
             "plan=%s  age=%.1fs  WP1(deg) sw=%.0f bo=%.1f ar=%.1f bk=%.1f\n"
             "entry flag=%d rot=%s R=%.2f(coff%.2f R1=%.2f R2=%.2f) sw=%.0f d=%.0f",
             PhaseName(phase_), current_seg_idx_, total_segments_,
             gate_boost_count_, gate_max_boost_count_,
             bucket_height_, TruckTopHeight() + bucket_clear_margin_m_,
             last_plan_trigger_.empty() ? "-" : last_plan_trigger_.c_str(),
             plan_age,
             Rad2Deg(last_plan_wp1_joint_.swing), Rad2Deg(last_plan_wp1_joint_.boom),
             Rad2Deg(last_plan_wp1_joint_.arm), Rad2Deg(last_plan_wp1_joint_.bucket),
             ed.flag, ed.rot_dir > 0 ? "CCW" : "CW", ed.R, ed.coff, ed.R1, ed.R2,
             ed.out_swing, ed.out_diff);
    visualizer_.PublishStatus(status_buf);
  }

  // 全局超时检查
  const double elapsed = (ros::Time::now() - execution_start_time_).toSec();
  if (elapsed > total_timeout_sec_ && phase_ != DumpPhase::kIdle &&
      phase_ != DumpPhase::kDone) {
    ROS_WARN("[dump_traj] total execution timeout (%.1fs), abort", elapsed);
    PublishTrajectoryFrame(current_joint_, false);
    phase_ = DumpPhase::kIdle;
    reporter_.ReportExecutionAbort();  // error_code=3：与正常完成区分
    reporter_.ReportFinishFlag(0.0);   // 异常中止：卸载未成功完成
    visualizer_.ClearSegmentTrajectory();
    return;
  }

  switch (phase_) {
    case DumpPhase::kPlanNextSegment:
      PlanCurrentSegment();
      break;

    case DumpPhase::kExecutingSegment: {
      // ---- Seg0 Phase 1：阶跃段特殊处理 ----
      if (current_seg_idx_ == 0 && !seg0_phase1_complete_) {
        // boom 与 swing 解耦：进入卸载后 boom 先阶跃到"中间角"，等待实测到达阈值内
        // 后再启动 PCHIP（mid→WP4.boom）逐帧抬升，避免液压响应延迟期间参考超前实际。
        // 超时兜底：等待超过 seg0_boom_pchip_timeout_sec_ 后强制启动（防死等）。
        if (!seg0_p1_boom_traj_.empty()) {
          if (!seg0_boom_pchip_started_) {
            // 等待 boom 实测到达 mid 附近
            const double boom_err_deg =
                std::abs(Rad2Deg(current_joint_.boom - seg0_p1_boom_mid_rad_));
            const double wait_age =
                (ros::Time::now() - seg_start_time_).toSec();
            if (boom_err_deg <= seg0_boom_pchip_threshold_deg_) {
              seg0_boom_pchip_started_ = true;
              seg0_boom_pchip_start_time_ = ros::Time::now();
              ROS_INFO("[dump_traj] seg0 boom PCHIP started: err=%.2f deg <= thr %.2f",
                       boom_err_deg, seg0_boom_pchip_threshold_deg_);
            } else if (wait_age >= seg0_boom_pchip_timeout_sec_) {
              seg0_boom_pchip_started_ = true;
              seg0_boom_pchip_start_time_ = ros::Time::now();
              ROS_WARN("[dump_traj] seg0 boom PCHIP force-started (timeout %.1fs, "
                       "err=%.2f deg > thr %.2f)",
                       seg0_boom_pchip_timeout_sec_, boom_err_deg,
                       seg0_boom_pchip_threshold_deg_);
            }
          }
          if (seg0_boom_pchip_started_) {
            // PCHIP 已启动：从启动时刻开始采样
            const double p1_boom_age =
                (ros::Time::now() - seg0_boom_pchip_start_time_).toSec();
            const size_t boom_idx = std::min(
                static_cast<size_t>(p1_boom_age * publish_rate_hz_),
                seg0_p1_boom_traj_.size() - 1);
            seg0_phase1_cmd_.boom = seg0_p1_boom_traj_[boom_idx].boom;
          } else {
            // 尚未启动：保持 mid 角指令（等待液压响应到位）
            seg0_phase1_cmd_.boom = seg0_p1_boom_mid_rad_;
          }
        } else {
          seg0_phase1_cmd_.boom = seg0_p1_boom_mid_rad_;
        }
        // bucket 实时姿态保持（用户规格）：每帧用实测 boom/arm 反馈角计算维持目标姿态角
        // 所需的参考 bucket 角并输出（非规划期算死的理论值）。单向约束：仅当姿态角 >=
        // 目标时回调收斗到 bucket_hold；否则保持上一帧参考（起点为 seg_start.bucket），
        // 避免反向张斗。bucket_hold 越限则裁剪到关节限位。
        const double bucket_hold_rad =
            Deg2Rad(bucket_attitude_target_deg_) - current_joint_.boom - current_joint_.arm;
        const double att_ref_deg =
            Rad2Deg(current_joint_.boom + current_joint_.arm + seg0_phase1_cmd_.bucket);
        if (att_ref_deg >= bucket_attitude_target_deg_) {
          seg0_phase1_cmd_.bucket = Deg2Rad(std::max(
              waypoint_params_.bucket_limit_lower_deg,
              std::min(waypoint_params_.bucket_limit_upper_deg, Rad2Deg(bucket_hold_rad))));
        }
        // ---- arm 条件打出（deploy）：boom 到位后限速送到 WP4.arm ----
        // 目的：消除 Phase1 的 arm 空窗期（原设计 arm 恒为起点角、全程不动）。
        // 三重保护：
        //  1) 触发时机：boom 到位（带 seg0_confirm_frames_ 连续帧确认，防单帧
        //     反馈噪声/臂架液压振荡误触发）；可选“即将到位”模式（on_boom_arrived=false）
        //     与 boom 举升并行，但 arm 外伸是高压动作，同帧抢泵流量风险高，默认关闭。
        //  2) 放行判据：IsArmDeploySafe() 路径级预检（bucket 按 Phase1 逐帧姿态保持建模）。
        //     姿态锁 −180° 时 Lt·sin(A)=0、斗齿对高度零贡献，dz/darm = La·cos(boom+arm)，
        //     变号点在 arm = −90°−boom（boom=40.5° → −130.5°）→ 常规工况打出 arm 是
        //     【抬升】齿尖（+1.8m 量级），反而主动弥补跨越厢帮的高度余量；仅低 boom
        //     （<25°）或过度卷收未锁姿态时存在小幅下探，故仍校「路径最低值」，避免途中
        //     跌破门控触发 StartGateBoost 的 arm 反向内收、与打出动作对抗（振荡/abort）。
        //  3) 执行方式：限速追赶（seg0_arm_deploy_dps_）而非硬阶跃，指令连续、
        //     无阀口冲击；因阀口本就饱和，时间收益与硬阶跃几乎相同。
        if (seg0_arm_deploy_enable_ && !seg0_arm_deploy_done_) {
          const double dep_boom_err =
              std::abs(Rad2Deg(current_joint_.boom - waypoints_[1].boom));
          const double dep_boom_thr = seg0_arm_deploy_on_boom_arrived_
                                          ? seg0_boom_tolerance_deg_
                                          : seg0_boom_soon_deg_;
          if (dep_boom_err <= dep_boom_thr) {
            ++seg0_boom_arrived_count_;
          } else {
            seg0_boom_arrived_count_ = 0;
          }
          const bool boom_ready =
              (dep_boom_err <= dep_boom_thr) &&
              (!seg0_arm_deploy_on_boom_arrived_ ||
               seg0_boom_arrived_count_ >= seg0_confirm_frames_);
          if (!seg0_arm_deploy_active_ && boom_ready) {
            double z_min_path = 0.0;
            double r_max_path = 0.0;
            if (IsArmDeploySafe(z_min_path, r_max_path)) {
              seg0_arm_deploy_active_ = true;
              seg0_arm_deploy_time_ = ros::Time::now();
              ROS_INFO("[dump_traj] seg0 arm deploy START: arm %.2f -> %.2f deg, "
                       "boom_err=%.2f deg (thr %.2f, confirm %d/%d frames), "
                       "rate-limited %.1f deg/s (not hard step)",
                       Rad2Deg(seg0_phase1_cmd_.arm),
                       Rad2Deg(waypoints_[1].arm), dep_boom_err, dep_boom_thr,
                       seg0_boom_arrived_count_, seg0_confirm_frames_,
                       seg0_arm_deploy_dps_);
            }
          }
          if (seg0_arm_deploy_active_) {
            const double target_deg = Rad2Deg(waypoints_[1].arm);
            const double cur_deg = Rad2Deg(seg0_phase1_cmd_.arm);
            const double remain_deg = target_deg - cur_deg;
            const double step_deg = seg0_arm_deploy_dps_ / publish_rate_hz_;
            if (std::abs(remain_deg) <= step_deg) {
              seg0_phase1_cmd_.arm = Deg2Rad(target_deg);
              seg0_arm_deploy_done_ = true;
              ROS_INFO("[dump_traj] seg0 arm deploy DONE in %.2fs: arm cmd=%.2f deg "
                       "(measured %.2f deg) -> Phase2 arm segment is flat",
                       (ros::Time::now() - seg0_arm_deploy_time_).toSec(),
                       target_deg, Rad2Deg(current_joint_.arm));
            } else {
              seg0_phase1_cmd_.arm =
                  Deg2Rad(cur_deg + std::copysign(step_deg, remain_deg));
            }
          }
        }
        // 发布指令（boom=阶跃到中间角后立即 PCHIP 升 WP4.boom, arm=冻结起点角或
        // deploy 后限速追赶 WP4.arm, swing=阶跃到"卡车附近", bucket 实时维持姿态）
        PublishTrajectoryFrame(seg0_phase1_cmd_, true);
        // Phase1→Phase2 跳转条件（用户规格 2026-10-19）：实际 boom 提升到 WP4.boom 附近
        // （|Δ| ≤ seg0_boom_tolerance_deg_）即跳转；若 arm deploy 已触发，额外等它走完
        // （arm_ready），避免 Phase2 起点 arm 落后导致重复外伸与门控反复振荡；deploy 未
        // 放行（路径预检不通过）时不阻塞，交给 Phase2 的 arm 段照常收尾。
        // 不用"swing 到位"作串行闸门：swing 是真机最慢关节（实测~5°/s），串行
        // 闸门会让 arm 全程冻住、整流程易超时。
        const double boom_err_deg =
            std::abs(Rad2Deg(current_joint_.boom - waypoints_[1].boom));
        const double swing_err_deg = ShortestAngularDistanceDeg(
            Rad2Deg(current_joint_.swing), Rad2Deg(seg0_phase1_cmd_.swing));
        const double p1_elapsed = (ros::Time::now() - seg_start_time_).toSec();
        const bool boom_arrived = boom_err_deg <= seg0_boom_tolerance_deg_;
        const bool p1_timeout = p1_elapsed > seg0_phase1_timeout_sec_;
        // arm_ready：deploy 未启用 / 未触发 / 已走完 → 不阻塞跳转
        const bool arm_ready = !seg0_arm_deploy_enable_ ||
                               !seg0_arm_deploy_active_ ||
                               seg0_arm_deploy_done_;
        if ((boom_arrived && arm_ready) || p1_timeout) {
          // 兜底：Phase1 超时（boom 未到位且卡滞）强制进 Phase2——arm 先动起来，swing
          // 在 Phase2 内靠"实测起点+时长含剩余行程"收敛，避免 Phase1 长时间卡死。
          // 高度门控不阻塞 Phase2 入口：深卷 arm 下该位姿齿尖必然低于阈值，阻塞会
          // 死锁在 boost（上机实测）；此处高度不足仅 WARN，门控干预后移到 Phase2 宽限
          // 期之后的每帧检查与 seg0/seg1 边界检查。
          if (!IsBucketAboveTruck()) {
            ROS_WARN("[dump_traj] seg0 phase1->2 (boom_err=%.2f deg, swing_err=%.2f deg) "
                     "but bucket below truck (height=%.2fm <= %.2fm); NOT blocking Phase2 "
                     "(gate deferred to phase2 grace / segment boundary)",
                     boom_err_deg, swing_err_deg, bucket_height_,
                     TruckTopHeight() + bucket_clear_margin_m_);
          }
          if (p1_timeout && !boom_arrived) {
            ROS_WARN("[dump_traj] seg0 Phase1 timeout (%.1fs > %.1fs, boom_err=%.2f deg, "
                     "swing_err=%.2f deg), force entering Phase2",
                     p1_elapsed, seg0_phase1_timeout_sec_, boom_err_deg,
                     swing_err_deg);
          }
          // Phase 1 完成：切换到 Phase 2（PCHIP 从当前关节角到 WP4）
          seg0_phase1_complete_ = true;
          seg0_phase2_start_time_ = ros::Time::now();
          const auto p2_t0 = std::chrono::steady_clock::now();
          const kinematics::JointState& wp4 = waypoints_[1];
          // Phase2 起点：取 Phase1 末帧指令值（非实测），保证位置环指令连续。
          // 纯位置环控制下，若从实测起规划会使指令回跳到滞后位置 → 误差瞬间归零 →
          // 阀芯回中 → 执行器减速/停顿 → "跟踪速度突降"。从指令接续则：
          //   1) 指令信号无跳变，位置环误差保持，执行器维持运动；
          //   2) PCHIP 行程缩短（指令领先实测），播完后指令保持在目标位，
          //      实测自然收敛；段完成仍靠实测+容差+连续帧确认，不会提前跳段。
          // v_start 仍取实测速度：匹配物理动量，保证 PCHIP 斜率与执行器当前速率一致。
          kinematics::JointState phase2_start = seg0_phase1_cmd_;
          double sw_diff = NormalizeRadToPi(phase2_start.swing - wp4.swing);
          phase2_start.swing = wp4.swing + sw_diff;
          // arm 收尾：Phase2 的 PCHIP 起点 arm 直接取 WP4.arm，故 arm 在 Phase2 内恒平。
          // 指令跳变量 = |WP4.arm − Phase1 末帧指令 arm|：deploy 已走完时为 0（无跳变）；
          // deploy 被路径预检拦下时等于整段行程（原设计行为，此时宽限期自适应拉长）。
          const double arm_cmd_jump_deg =
              std::abs(Rad2Deg(wp4.arm - seg0_phase1_cmd_.arm));
          phase2_start.arm = wp4.arm;
          // 计算 Phase 2 时长（arm 已阶跃到位，仅 boom/swing 决定时长）
          double p2_boom_diff = std::abs(Rad2Deg(wp4.boom - phase2_start.boom));
          double p2_swing_diff = std::abs(Rad2Deg(wp4.swing - phase2_start.swing));
          double p2_arm_diff = std::abs(Rad2Deg(wp4.arm - phase2_start.arm));  // =0
          double p2_time = std::max({
              p2_boom_diff / waypoint_params_.seg0_boom_vel_dps,
              p2_swing_diff / waypoint_params_.swing_vel_dps,
              p2_arm_diff / waypoint_params_.seg0_arm_vel_dps});
          p2_time = std::max(p2_time, kMinSegmentTime);
          // Phase2 起点切线取实测速度：匹配物理动量（指令连续但执行器有惯性，
          // 斜率与当前速率一致可避免 PCHIP 首帧过缓导致实测追上指令后误差变号）
          kinematics::JointState v_start = vel_estimator_.Estimate();
          v_start.arm = 0.0;  // arm 已阶跃到 WP4 并保持，起点速度置 0
          // Phase2 终点切线 = WP4 标称切线（条件飞越）：门控满足时不在 WP4 停稳，而以
          // 该切线连续过渡到 Seg1（Seg1 起点 v_start 同源 wp_tangents_[1]，保 C1 连续）。
          // arm 分量置 0：Phase2 期间 arm 已阶跃到 WP4 并保持(Δ=0)，末速度自然为 0，
          // 避免 Δ=0 + 非零切线致 PCHIP 超调（arm 外伸由 Seg1 起点重新启动）。
          kinematics::JointState v_end = wp_tangents_[1];
          v_end.arm = 0.0;
          // 起/终点斜率可衔接约束：p2_time ≤ 3Δ/|v|（Fritsch-Carlson α,β≤3，防超调）
          auto slope_cap = [&](double diff_deg, double v_dps) {
            if (std::abs(v_dps) < 1e-6 || diff_deg < 1e-6) return p2_time;
            return 3.0 * diff_deg / std::abs(v_dps);
          };
          p2_time = std::min(p2_time, slope_cap(p2_boom_diff, Rad2Deg(v_start.boom)));
          p2_time = std::min(p2_time, slope_cap(p2_swing_diff, Rad2Deg(v_start.swing)));
          p2_time = std::min(p2_time, slope_cap(p2_arm_diff, Rad2Deg(v_start.arm)));
          // 终点切线非零（WP4 飞越衔接）：同样受 3Δ/|v_end| 约束，防 WP4 处 overshoot
          p2_time = std::min(p2_time, slope_cap(p2_boom_diff, Rad2Deg(v_end.boom)));
          p2_time = std::min(p2_time, slope_cap(p2_swing_diff, Rad2Deg(v_end.swing)));
          p2_time = std::max(p2_time, kMinSegmentTime);
          seg_trajectory_ = InterpolateSegmentWithTangents(
              phase2_start, wp4, v_start, v_end,
              p2_time, 1.0 / publish_rate_hz_);
          seg_frame_idx_ = 0;
          seg_planned_time_ = p2_time;
          // Phase2 门控宽限期自适应：deploy 已走完 → arm 在 Phase2 内恒平，且姿态保持下
          // 打出 arm 本就把齿尖抬升（boom=40.5° 时 −117.6°→−60° 约 +1.8m），用配置宽限期
          // 即可；deploy 未放行 → 预检已判定沿 arm 路径 z_min ≤ gate（低 boom / 未锁姿态的
          // 下探工况），而本帧 arm_cmd_jump 会把斗杆一次打到 WP4、重现该下探，若宽限期
          // 短于 Phase2 时长则途中跌破门控 → StartGateBoost 反向内收 arm 与外伸指令对抗。
          // 故此时宽限期覆盖整段，高度安全由段边界 AdvanceToNextSegment 的必判兜底。
          seg0_phase2_grace_eff_sec_ =
              (seg0_arm_deploy_enable_ && seg0_arm_deploy_done_)
                  ? seg0_phase2_gate_grace_sec_
                  : std::max(seg0_phase2_gate_grace_sec_, p2_time);
          seg_start_time_ = ros::Time::now();
          confirm_count_ = 0;
          visualizer_.PublishSegmentTrajectory(seg_trajectory_, *solver_);
          ROS_INFO("[dump_traj] seg0 Phase1->Phase2 (%s): boom_err=%.2f deg, "
                   "swing_err=%.2f deg, height=%.2fm, PCHIP boom=%.1f->%.1f "
                   "swing=%.1f->%.1f deg, "
                   "v_start bm=%.2f sw=%.2f deg/s, %zu frames, %.2fs, "
                   "planning %.2f ms",
                   boom_arrived ? "boom arrived" : "phase1 timeout",
                   boom_err_deg, swing_err_deg, bucket_height_,
                   Rad2Deg(phase2_start.boom), Rad2Deg(wp4.boom),
                   Rad2Deg(phase2_start.swing), Rad2Deg(wp4.swing),
                   Rad2Deg(v_start.boom), Rad2Deg(v_start.swing),
                   seg_trajectory_.size(), p2_time,
                   std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - p2_t0).count());
          if (arm_cmd_jump_deg > 1.0) {
            ROS_WARN("[dump_traj] seg0 Phase2 arm cmd jump %.2f deg (deploy %s), "
                     "gate grace extended %.1f -> %.2fs to cover whole Phase2 "
                     "(avoid boost fighting arm extension); height safety falls "
                     "back to segment-boundary check",
                     arm_cmd_jump_deg,
                     seg0_arm_deploy_enable_ ? "withheld by path check"
                                             : "disabled",
                     seg0_phase2_gate_grace_sec_, seg0_phase2_grace_eff_sec_);
          }
        }
        break;
      }

      // ---- 通用段执行逻辑（Seg0 Phase2 / Seg1 / Seg2）----
      const SegResult seg_result = CheckSegmentProgress();
      if (seg_result == SegResult::kComplete) {
        AdvanceToNextSegment();
        // 飞越推进：同一帧内立即规划并发布下一段首帧，消除切换间隙。
        // 否则经 kPlanNextSegment 中转会停发 1~2 帧（恒定保持上一段末点），
        // 在飞越点处产生指令停顿/速度跌零，破坏整段平滑。
        if (phase_ == DumpPhase::kPlanNextSegment) {
          PlanCurrentSegment();
          if (phase_ == DumpPhase::kExecutingSegment && !seg_trajectory_.empty()) {
            // 飞越首帧也须应用 bucket 条件开斗覆盖（跨段不清零）
            kinematics::JointState first_frame = seg_trajectory_[0];
            if (bucket_open_active_ || bucket_open_done_) {
              first_frame.bucket = bucket_open_done_
                                       ? waypoints_.back().bucket
                                       : bucket_open_cmd_rad_;
            }
            PublishTrajectoryFrame(first_frame, true);
            seg_frame_idx_ = 1;
          }
        }
        return;
      }
      if (seg_result == SegResult::kEnterGate) {
        // 转入高度门控：清空速度历史，等待/boost 重试跨越
        vel_estimator_.Clear();
        gate_hold_cmd_ = current_joint_;
        gate_start_time_ = ros::Time::now();
        phase_ = DumpPhase::kWaitBucketClear;
        return;
      }
      // kContinue：逐帧发布
      kinematics::JointState frame;
      if (seg_frame_idx_ < seg_trajectory_.size()) {
        frame = seg_trajectory_[seg_frame_idx_];
        ++seg_frame_idx_;
      } else {
        frame = seg_trajectory_.back();
      }

      // ---- 铲斗条件开斗覆盖（Seg1+）----
      // 门控通过后开始监视：swing 对正卡车中心 → 限速开斗；偏离 → 冻结保持。
      if (bucket_open_enable_ && current_seg_idx_ >= 1 &&
          !bucket_open_done_ && waypoints_.size() >= 2) {
        const double truck_swing_deg = Rad2Deg(waypoints_.back().swing);
        const double cur_swing_deg = Rad2Deg(current_joint_.swing);
        const double sw_err =
            ShortestAngularDistanceDeg(cur_swing_deg, truck_swing_deg);

        if (!bucket_open_active_ && sw_err <= bucket_open_swing_thr_deg_) {
          // 首次触发：从当前 PCHIP 桢的 bucket 开始
          bucket_open_active_ = true;
          bucket_open_cmd_rad_ = frame.bucket;
          ROS_INFO("[dump_traj] bucket open START: swing_err=%.2f deg <= thr "
                   "%.2f, bucket %.2f -> target %.2f deg @%.1f deg/s",
                   sw_err, bucket_open_swing_thr_deg_,
                   Rad2Deg(bucket_open_cmd_rad_),
                   Rad2Deg(waypoints_.back().bucket), bucket_open_dps_);
        }

        if (bucket_open_active_) {
          if (sw_err > bucket_open_swing_thr_deg_) {
            // swing 偏离：暂停开斗，冻结 bucket 指令在当前位置
            if (!bucket_open_paused_) {
              bucket_open_paused_ = true;
              ROS_WARN("[dump_traj] bucket open PAUSED: swing_err=%.2f deg > "
                       "thr %.2f, bucket held at %.2f deg",
                       sw_err, bucket_open_swing_thr_deg_,
                       Rad2Deg(bucket_open_cmd_rad_));
            }
            // bucket_open_cmd_rad_ 不变（冻结）
          } else {
            // swing 对正：继续/恢复开斗
            if (bucket_open_paused_) {
              bucket_open_paused_ = false;
              ROS_INFO("[dump_traj] bucket open RESUMED: swing_err=%.2f deg, "
                       "bucket at %.2f deg",
                       sw_err, Rad2Deg(bucket_open_cmd_rad_));
            }
            const double target_rad = waypoints_.back().bucket;
            const double remain = target_rad - bucket_open_cmd_rad_;
            const double step =
                Deg2Rad(bucket_open_dps_) / publish_rate_hz_;
            if (std::abs(remain) <= step) {
              bucket_open_cmd_rad_ = target_rad;
              bucket_open_done_ = true;
              ROS_INFO("[dump_traj] bucket open DONE: bucket=%.2f deg "
                       "(target reached, seg_idx=%d)",
                       Rad2Deg(target_rad), current_seg_idx_);
            } else {
              bucket_open_cmd_rad_ += std::copysign(step, remain);
            }
          }
          frame.bucket = bucket_open_cmd_rad_;  // 覆盖 PCHIP bucket
        }
      } else if (bucket_open_done_) {
        // 已完成：保持目标角（不让 PCHIP 拉回）
        frame.bucket = waypoints_.back().bucket;
      }

      PublishTrajectoryFrame(frame, true);
      break;
    }

    case DumpPhase::kWaitBucketClear:
      if (IsBucketAboveTruck()) {
        ROS_INFO("[dump_traj] bucket cleared truck top (height=%.2fm > %.2fm), "
                 "advancing to segment %d",
                 bucket_height_, TruckTopHeight() + bucket_clear_margin_m_,
                 current_seg_idx_);
        phase_ = DumpPhase::kPlanNextSegment;
      } else {
        const double gate_elapsed =
            (ros::Time::now() - gate_start_time_).toSec();
        if (gate_elapsed > gate_timeout_sec_) {
          // 门控超时：自动追加 boom 提升重试；次数耗尽则终止卸载
          if (gate_boost_count_ >= gate_max_boost_count_) {
            ROS_WARN("[dump_traj] bucket still below truck top after %d boosts "
                     "(height=%.2fm, need > %.2fm), abort",
                     gate_boost_count_, bucket_height_,
                     TruckTopHeight() + bucket_clear_margin_m_);
            PublishTrajectoryFrame(current_joint_, false);
            phase_ = DumpPhase::kIdle;
            reporter_.ReportExecutionAbort();  // error_code=3：门控失败中止
            reporter_.ReportFinishFlag(0.0);   // 异常中止：卸载未成功完成
            visualizer_.ClearSegmentTrajectory();
          } else if (StartGateBoost()) {
            ++gate_boost_count_;
          } else {
            ROS_WARN("[dump_traj] boom already at upper limit, cannot boost, "
                     "abort");
            PublishTrajectoryFrame(current_joint_, false);
            phase_ = DumpPhase::kIdle;
            reporter_.ReportExecutionAbort();  // error_code=3：boom 到限中止
            reporter_.ReportFinishFlag(0.0);   // 异常中止：卸载未成功完成
            visualizer_.ClearSegmentTrajectory();
          }
        } else {
          // 等待期间恒定发布锁存姿态（不跟随反馈，避免液压保压沉降被逐帧追认成下沉指令）
          PublishTrajectoryFrame(gate_hold_cmd_, true);
        }
      }
      break;

    case DumpPhase::kGateBoost: {
      // 指令朝目标步进（按 boom 提升限速，arm 联动保姿态）
      const double step =
          Deg2Rad(waypoint_params_.seg0_boom_vel_dps) / publish_rate_hz_;
      if (boost_cmd_.boom < boost_target_.boom) {
        boost_cmd_.boom = std::min(boost_cmd_.boom + step, boost_target_.boom);
      }
      if (boost_cmd_.arm > boost_target_.arm) {  // arm 反向联动（Δarm=-Δboom）
        boost_cmd_.arm = std::max(boost_cmd_.arm - step, boost_target_.arm);
      }
      PublishTrajectoryFrame(boost_cmd_, true);

      // 完成判定：仅检查动臂是否到达提升目标。
      // 容差必须 < gate_boost_boom_deg_（boost 增量）：否则起始 boom_err(=增量)
      // 就 <= 容差，首帧即误判完成、boom 根本不动（boost 空转）。
      const double boom_err = std::abs(
          Rad2Deg(current_joint_.boom - boost_target_.boom));
      if (boom_err <= gate_boost_tolerance_deg_) {
        ROS_INFO("[dump_traj] gate boost %d done (boom=%.1f deg), "
                 "re-checking bucket height",
                 gate_boost_count_, Rad2Deg(current_joint_.boom));
        gate_hold_cmd_ = boost_cmd_;  // 锁存抬升后的指令位姿
        gate_start_time_ = ros::Time::now();
        phase_ = DumpPhase::kWaitBucketClear;
        break;
      }
      // 超时兜底：指令走完但反馈未跟随 → 回门控以当前高度重新判定
      const double boost_expected = gate_boost_boom_deg_ /
          std::max(waypoint_params_.seg0_boom_vel_dps, 1e-6);
      const double boost_timeout =
          std::max(boost_expected * segment_timeout_factor_, 1.5);
      if ((ros::Time::now() - boost_start_time_).toSec() > boost_timeout) {
        ROS_WARN("[dump_traj] gate boost timeout (boom_err=%.2fdeg), "
                 "re-checking bucket height anyway",
                 std::abs(Rad2Deg(current_joint_.boom - boost_target_.boom)));
        gate_hold_cmd_ = boost_cmd_;  // 锁存抬升后的指令位姿
        gate_start_time_ = ros::Time::now();
        phase_ = DumpPhase::kWaitBucketClear;
      }
      break;
    }

    case DumpPhase::kDone:
    case DumpPhase::kIdle:
      // 空闲/完成态：timer 常开，持续发布臂架可视化（跟随实时反馈关节角），
      // 节点运行期间 RViz 中挖机与工作装置始终可见；
      // 反馈未就绪前不发布（避免用默认零角画错误姿态）
      if (swing_valid_ && joints_valid_) {
        visualizer_.PublishExcavator(solver_->geometry(), current_joint_);
      }
      break;
  }
}

// ==================== 在线规划方法 ====================

void DumpTrajectoryNode::PlanCurrentSegment() {
  // 规划计算耗时统计（steady_clock：不受 /use_sim_time 仿真时钟影响）
  const auto plan_t0 = std::chrono::steady_clock::now();
  if (current_seg_idx_ >= total_segments_) {
    // 所有段完成
    PublishTrajectoryFrame(waypoints_.back(), false);
    phase_ = DumpPhase::kDone;
    reporter_.ReportFinishFlag(1.0);
    visualizer_.ClearSegmentTrajectory();
    ROS_INFO("[dump_traj] all segments complete, done");
    return;
  }

  // 起点选择：
  //  - 飞越点（内部非门控）→ 用标称航路点，保证段间指令位置连续（不回跳到滞后实测值，
  //    否则会在飞越点处产生指令位置阶跃）；
  //  - 停止点（首点/门控点）→ 用实时关节角，消除累积误差。
  const kinematics::JointState& seg_end = waypoints_[current_seg_idx_ + 1];
  const bool start_flythrough = IsFlythroughWaypoint(current_seg_idx_);
  kinematics::JointState seg_start;
  if (start_flythrough) {
    seg_start = waypoints_[current_seg_idx_];
  } else {
    seg_start = current_joint_;
    // 将起点 swing 展开到与目标航路点同一周期（处理 0°/360° 跨越）
    const double swing_diff_raw = NormalizeRadToPi(seg_start.swing - seg_end.swing);
    seg_start.swing = seg_end.swing + swing_diff_raw;
  }

  // 计算段时间：基于实际剩余角度差
  double max_time = 0.0;
  double swing_diff = std::abs(Rad2Deg(seg_end.swing - seg_start.swing));
  double boom_diff = std::abs(Rad2Deg(seg_end.boom - seg_start.boom));
  double arm_diff = std::abs(Rad2Deg(seg_end.arm - seg_start.arm));
  double bkt_diff = std::abs(Rad2Deg(seg_end.bucket - seg_start.bucket));

  // Seg0 是否启用两阶段（Phase1 回转+boom 随动插值 + Phase2 PCHIP）策略：
  // 仅当 boom 需要显著抬升时启用。boom 持平/下降时退化为纯 PCHIP——
  // 避免动臂下降段引入重力助势自由下落、回油节流口吸空。
  bool seg0_two_phase = false;
  if (current_seg_idx_ == 0) {
    const double boom_rise_rad = seg_end.boom - seg_start.boom;
    const double boom_rise_deg = Rad2Deg(boom_rise_rad);
    // 小行程退化保护：boom 抬升量不足切换阈值的 seg0_min_step_factor 倍时，
    // Phase1 的 boom 随动幅度过小、两阶段无意义，直接走纯 PCHIP 更平滑安全。
    seg0_two_phase =
        (boom_rise_deg >= seg0_min_step_factor_ * seg0_switch_threshold_deg_);
    // 非两阶段：直接标记 Phase1 完成，走通用 PCHIP 执行分支
    seg0_phase1_complete_ = !seg0_two_phase;
    // arm deploy 状态复位：每轮卸载（含重规划 Seg0）都必须清零，否则第二轮会带着
    // 上一轮的 done=true 直接跳过打出，arm 退回全程冻结的旧行为。
    seg0_arm_deploy_active_ = false;
    seg0_arm_deploy_done_ = false;
    seg0_boom_arrived_count_ = 0;
    seg0_boom_pchip_started_ = false;
    seg0_phase2_grace_eff_sec_ = 0.0;
    // 铲斗条件开斗状态复位：每轮卸载都必须清零，否则第二轮带着上一轮的 done=true
    // 直接跳过开斗。放在 seg_idx==0 内保证跨段（Seg1→Seg2）不清零。
    bucket_open_active_ = false;
    bucket_open_done_ = false;
    bucket_open_paused_ = false;
    bucket_open_cmd_rad_ = 0.0;
    if (seg0_two_phase) {
      seg0_phase1_cmd_ = seg_start;  // arm/bucket/swing/boom 先继承起点
      // boom 阶跃到"中间角"（与 swing 进度解耦，替代旧"随 swing 进度连续插值抬升"）：
      // mid = WP1.boom + cof·(WP4.boom − WP1.boom)，cof∈[0,1] 可配。Phase1 期间 boom
      // 指令恒为 mid（进入 dump 即阶跃，plant 按液压能力快速抬升并保持）；待 swing 阶跃
      // 到位、高度门控通过后，由 Phase2 的时间 PCHIP 从 mid 平滑收尾到 WP4。
      const double boom_cof = std::clamp(seg0_boom_pchip_start_cof_, 0.0, 1.0);
      seg0_p1_boom_mid_rad_ =
          seg_start.boom + boom_cof * (seg_end.boom - seg_start.boom);
      seg0_phase1_cmd_.boom = seg0_p1_boom_mid_rad_;  // boom 阶跃指令（首帧）
      // boom 阶跃后立即从 mid 并行 PCHIP 到 WP4.boom（用户规格 2026-10-19：进入卸载阶段
      // boom 即从权重中间角抬升，不等 swing 到位/Phase2）：时长 = |WP4.boom − mid| /
      // seg0_boom_vel_dps、两端切线零，TimerCallback 在 Phase1 期间按段 elapsed 逐帧采样
      // 发布、播完保持 WP4.boom；Phase2 从实测 boom 续接收尾（差≈0）。
      {
        kinematics::JointState b0{}, b1{}, vb0{}, vb1{};
        b0.boom = seg0_p1_boom_mid_rad_;
        b1.boom = seg_end.boom;
        seg0_p1_boom_time_sec_ = std::max(
            std::abs(Rad2Deg(b1.boom - b0.boom)) /
                std::max(waypoint_params_.seg0_boom_vel_dps, 1e-6),
            kMinSegmentTime);
        seg0_p1_boom_traj_ = InterpolateSegmentWithTangents(
            b0, b1, vb0, vb1, seg0_p1_boom_time_sec_, 1.0 / publish_rate_hz_);
      }
      // arm 在 Phase1 的处置（规格更新：不再全程冻结）：boom 到位（带连续帧确认）后，
      // 经 IsArmDeploySafe() 路径级预检放行，则以 seg0_arm_deploy_dps_ 限速追赶 WP4.arm，
      // 消除 arm 空窗期；预检不通过（外伸途中会跌破门控、且齿尖已进入厢帮方位）时保持
      // 冻结在起点角，仍由 Phase2 首帧一次打到 WP4.arm（原行为）。
      // 触发时机与 boom 举升错开的理由：boom(高压举升)+arm 同帧饱和会抢泵流量。
      // swing 阶跃到"卡车附近"（段终点 swing 沿回转方向偏移固定角度）：
      // Phase1 期间 swing 阀口饱和快速回转，到达偏移目标后检查高度门控，
      // 通过则 Phase2 PCHIP 平滑收尾到段终点 swing（决策 1：固定偏移角）。
      const double sw_travel_rad = seg_end.swing - seg_start.swing;
      const double sw_offset_rad = Deg2Rad(seg0_swing_offset_deg_);
      if (std::abs(sw_travel_rad) > sw_offset_rad) {
        const double sw_dir = (sw_travel_rad >= 0.0) ? 1.0 : -1.0;
        seg0_phase1_cmd_.swing = seg_end.swing - sw_dir * sw_offset_rad;
      } else {
        // swing 行程不足偏移量：直接阶跃到段终点（Phase2 swing 行程为 0）
        seg0_phase1_cmd_.swing = seg_end.swing;
      }
      // bucket 不在此预算理论值：Phase1 每帧按实测 boom/arm 反馈角实时计算参考 bucket 角
      // 以维持姿态（见 TimerCallback）。seg0_phase1_cmd_.bucket 先继承起点角，作为
      // 姿态未超目标时的保持基准。
      // Phase1 独立超时：boom 全程与 swing 阶跃并行 → 取较大者；arm deploy 在 boom 到位
      // 后才启动，属串行追加 → 用加法而非 max（否则预算不足，会在 arm 追赶途中误判超时、
      // 把未走完的 arm 甩给 Phase2 阶跃，重新引入指令跳变）。
      const double swing_step_deg =
          std::abs(Rad2Deg(seg0_phase1_cmd_.swing - seg_start.swing));
      const double arm_deploy_sec =
          seg0_arm_deploy_enable_
              ? std::abs(Rad2Deg(seg_end.arm - seg_start.arm)) /
                    std::max(seg0_arm_deploy_dps_, 1e-6)
              : 0.0;
      seg0_phase1_timeout_sec_ = std::max(
          kMinSegmentTime,
          (std::max(
               std::abs(boom_rise_deg) /
                   std::max(waypoint_params_.seg0_boom_vel_dps, 1e-6),
               swing_step_deg /
                   std::max(seg0_phase1_swing_dps_, 1e-6)) +
           arm_deploy_sec) *
              segment_timeout_factor_);
    }
    // 段时间取 boom 和 swing 主导关节的较大值
    max_time = std::max(
        boom_diff / waypoint_params_.seg0_boom_vel_dps,
        swing_diff / waypoint_params_.swing_vel_dps);
  } else if (current_seg_idx_ == 1) {
    // Seg1: WP4→WP5（swing 到位 + arm 过渡；boom 保持=WP4.boom 不下降，boom_diff≡0）
    max_time = std::max({
        swing_diff / waypoint_params_.swing_vel_dps,
        boom_diff / waypoint_params_.unload_boom_vel_dps,
        arm_diff / waypoint_params_.unload_arm_vel_dps});
  } else {
    // Seg2: WP5→WP6（arm/bucket/boom 均在运动）
    max_time = std::max({
        boom_diff / waypoint_params_.unload_boom_vel_dps,
        arm_diff / waypoint_params_.unload_arm_vel_dps,
        bkt_diff / waypoint_params_.unload_bucket_vel_dps});
  }
  max_time = std::max(max_time, kMinSegmentTime);

  // Seg0 两阶段策略：Phase 1 期间不生成 PCHIP 轨迹（恒定发布阶跃指令）；
  // Seg0 退化（boom 不抬升）与 Seg1/Seg2 均生成 PCHIP 局部轨迹
  if (current_seg_idx_ == 0 && seg0_two_phase) {
    seg_trajectory_.clear();
    seg_frame_idx_ = 0;
  } else {
    // Seg0(退化)/Seg1/Seg2：使用 PCHIP 插值生成局部轨迹
    // 起点切线：
    //  - 飞越点 → 取标称目标切线 wp_tangents_[idx]（与上一段 v_end 同源，保证段间 C1 连续，
    //    使整段卸载指令速度不在航路点处跌零）；
    //  - 停止点 → 从反馈估计实际速度（门控停车后 history 清空自然返回 0）。
    kinematics::JointState v_start{};
    if (start_flythrough) {
      v_start = wp_tangents_[current_seg_idx_];
    } else {
      v_start = vel_estimator_.Estimate();
    }
    // 终点切线：从预计算的目标切线取
    const kinematics::JointState& v_end = wp_tangents_[current_seg_idx_ + 1];
    seg_trajectory_ = InterpolateSegmentWithTangents(
        seg_start, seg_end, v_start, v_end, max_time, 1.0 / publish_rate_hz_);
    seg_frame_idx_ = 0;

    // 可视化：更新当前段轨迹折线
    visualizer_.PublishSegmentTrajectory(seg_trajectory_, *solver_);

    ROS_INFO("[dump_traj] segment %d planned (PCHIP): %zu frames, %.2fs "
             "(v_start: sw=%.2f bm=%.2f | v_end: sw=%.2f bm=%.2f)",
             current_seg_idx_, seg_trajectory_.size(), max_time,
             Rad2Deg(v_start.swing), Rad2Deg(v_start.boom),
             Rad2Deg(v_end.swing), Rad2Deg(v_end.boom));
  }

  seg_start_time_ = ros::Time::now();
  seg_planned_time_ = max_time;
  confirm_count_ = 0;

  if (current_seg_idx_ == 0 && seg0_two_phase) {
    ROS_INFO("[dump_traj] segment 0 planned (two-phase): boom step %.1f->%.1f deg "
             "(cof=%.2f, swing-decoupled; Phase1 PCHIP %.1f->%.1f in parallel, %.2fs), "
             "arm %s %.1f -> %.1f deg @%.1f deg/s, "
             "swing step %.1f->%.1f deg (offset=%.1f), threshold=%.1f deg, "
             "phase1_timeout=%.2fs, time=%.2fs",
             Rad2Deg(seg_start.boom),
             Rad2Deg(seg0_p1_boom_mid_rad_),
             seg0_boom_pchip_start_cof_,
             Rad2Deg(seg0_p1_boom_mid_rad_),
             Rad2Deg(seg_end.boom),
             seg0_p1_boom_time_sec_,
             seg0_arm_deploy_enable_ ? "deploy" : "hold",
             Rad2Deg(seg0_phase1_cmd_.arm),
             Rad2Deg(seg_end.arm),
             seg0_arm_deploy_dps_,
             Rad2Deg(seg_start.swing),
             Rad2Deg(seg0_phase1_cmd_.swing),
             seg0_swing_offset_deg_,
             seg0_switch_threshold_deg_, seg0_phase1_timeout_sec_, max_time);
  } else if (current_seg_idx_ == 0) {
    ROS_INFO("[dump_traj] segment 0 single-phase PCHIP (boom rise=%.1f deg < %.1f deg "
             "= factor %.1f x threshold %.1f, skip two-phase)",
             Rad2Deg(seg_end.boom - seg_start.boom),
             seg0_min_step_factor_ * seg0_switch_threshold_deg_,
             seg0_min_step_factor_,
             seg0_switch_threshold_deg_);
  }

  // 每段规划计算耗时（含段时长推导与 PCHIP 采样；Seg0 两阶段时仅计 Phase1 预算）
  const double plan_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - plan_t0).count();
  ROS_INFO("[dump_traj] segment %d planning time: %.2f ms", current_seg_idx_,
           plan_ms);

  phase_ = DumpPhase::kExecutingSegment;
}

DumpTrajectoryNode::SegResult DumpTrajectoryNode::CheckSegmentProgress() {
  // 0. 飞越段（终点为内部航路点）：指令轨迹播完即推进，不做“到位 + 确认保持”，
  //    避免在航路点处停稳——保证整段卸载指令连续平滑（C1）。
  if (IsFlythroughWaypoint(current_seg_idx_ + 1)) {
    // Seg0（WP4 现为条件飞越点）：Phase2 宽限期过后每帧连续检测齿尖高度门控，一旦不足
    // 立即转入 boost 重试（防刮帮）。宽限期内（Phase2 刚启动）不判：此时 boom 正从中间角
    // PCHIP 抬升、齿尖偏低是设计预期，判定会立刻误掐断抬升（深卷位姿下必然低于阈值）。
    const double p2_age_sec = (ros::Time::now() - seg0_phase2_start_time_).toSec();
    // 宽限期取自适应值（Phase1->Phase2 切换时按 deploy 是否走完算出）：deploy 已走完 →
    // Phase2 内 arm 恒平（且打出本身已抬升齿尖），用配置值；未放行 → 预检已判定沿 arm
    // 路径存在低于门控的下探（低 boom / 未锁姿态工况），而 Phase2 首帧阶跃打出 arm 会重现
    // 它，宽限期须覆盖整段，否则途中破门控触发 boost 反向内收 arm、与外伸指令对抗。
    // Seg0 退化（非两阶段）时 grace_eff 未赋值(=0)，回落配置值保持原行为。
    const double p2_grace_sec = (seg0_phase2_grace_eff_sec_ > 0.0)
                                    ? seg0_phase2_grace_eff_sec_
                                    : seg0_phase2_gate_grace_sec_;
    if (current_seg_idx_ == 0 && seg0_height_gate_ && !IsBucketAboveTruck() &&
        p2_age_sec > p2_grace_sec) {
      ROS_WARN("[dump_traj] flythrough seg0 bucket dropped below truck top "
               "(height=%.2fm <= %.2fm, phase2 age %.1fs > grace %.1fs), "
               "entering height gate for boost-retry",
               bucket_height_, TruckTopHeight() + bucket_clear_margin_m_,
               p2_age_sec, p2_grace_sec);
      return SegResult::kEnterGate;
    }
    // 段超时兜底（含 Seg1 的 swing 收敛等待期）：超时强制推进，防卡死
    const double ft_elapsed = (ros::Time::now() - seg_start_time_).toSec();
    const double ft_timeout =
        std::max(segment_times_[current_seg_idx_], seg_planned_time_) *
        segment_timeout_factor_;
    if (ft_elapsed > ft_timeout) {
      ROS_WARN("[dump_traj] flythrough segment %d timeout (%.1fs > %.1fs), advancing",
               current_seg_idx_, ft_elapsed, ft_timeout);
      return SegResult::kComplete;
    }
    if (seg_frame_idx_ >= seg_trajectory_.size()) {
      // Seg1 条件飞越等待（用户规格 2026-10-19）：指令播完后还须等 swing 实际到位
      // （|Δswing| ≤ seg1_swing_deg，连续 segment_confirm_frames 帧确认）才推进。
      // swing 是真机最慢关节，仅"播完即推进"会让 swing 带大滞后进入卸载段
      // （错误方位开斗）。等待期间恒持末帧（TimerCallback kContinue 分支持续发布
      // back()）；swing 已跟准时零等待，飞越连续性不受影响；卡死由上方段超时兜底。
      if (current_seg_idx_ == 1) {
        const double sw_err_deg = ShortestAngularDistanceDeg(
            Rad2Deg(current_joint_.swing), Rad2Deg(waypoints_[2].swing));
        if (sw_err_deg > seg1_swing_tolerance_deg_) {
          confirm_count_ = 0;
          return SegResult::kContinue;
        }
        ++confirm_count_;
        if (confirm_count_ >= segment_confirm_frames_) {
          ROS_INFO("[dump_traj] flythrough segment 1 complete: playback done + "
                   "swing arrived (err=%.2f deg <= %.2f deg, confirmed %d/%d "
                   "frames), advancing",
                   sw_err_deg, seg1_swing_tolerance_deg_, confirm_count_,
                   segment_confirm_frames_);
          return SegResult::kComplete;
        }
        return SegResult::kContinue;
      }
      const double ft_err = ComputeSegError(current_seg_idx_);
      ROS_INFO("[dump_traj] flythrough segment %d command complete (err_ratio=%.3f), "
               "advancing without stop", current_seg_idx_, ft_err);
      return SegResult::kComplete;
    }
    return SegResult::kContinue;
  }

  // 1. 主判定：该段所有主导关节逐关节达标（归一化误差 <= 1.0），需连续 N 帧确认。
  //    Seg0 用更高的确认帧数以覆盖 boom 阶跃后的臂架液压振荡模态（防抖 +
  //    防止高度门控在振荡中被瞬时值抖过）。
  const double seg_err_ratio = ComputeSegError(current_seg_idx_);
  const int confirm_need =
      (current_seg_idx_ == 0) ? seg0_confirm_frames_ : segment_confirm_frames_;

  if (seg_err_ratio <= 1.0) {
    ++confirm_count_;
    if (confirm_count_ >= confirm_need) {
      ROS_INFO("[dump_traj] segment %d complete (err_ratio=%.3f <= 1.0, "
               "confirmed %d/%d frames)",
               current_seg_idx_, seg_err_ratio, confirm_count_, confirm_need);
      return SegResult::kComplete;
    }
  } else {
    confirm_count_ = 0;
  }

  // 2. 兖底：段超时处理
  double seg_elapsed = (ros::Time::now() - seg_start_time_).toSec();
  double seg_base_time =
      std::max(segment_times_[current_seg_idx_], seg_planned_time_);
  double seg_timeout = seg_base_time * segment_timeout_factor_;
  if (seg_elapsed > seg_timeout) {
    // 安全优先：seg0 高度门控未达标时超时不强推（防止铲斗高度不足跨越卡车），
    // 转入高度门控复用 boost 重试机制；次数耗尽由门控状态统一终止
    if (current_seg_idx_ == 0 && seg0_height_gate_ && !IsBucketAboveTruck()) {
      ROS_ERROR("[dump_traj] segment 0 timeout with bucket below truck top "
                "(height=%.2fm <= %.2fm), entering height gate for boost-retry "
                "instead of forcing advance",
                bucket_height_, TruckTopHeight() + bucket_clear_margin_m_);
      return SegResult::kEnterGate;
    }
    ROS_WARN("[dump_traj] segment %d timeout (%.1fs > %.1fs), err_ratio=%.3f, "
             "forcing advance",
             current_seg_idx_, seg_elapsed, seg_timeout, seg_err_ratio);
    return SegResult::kComplete;
  }

  return SegResult::kContinue;
}

double DumpTrajectoryNode::ComputeSegError(int seg_idx) const {
  const kinematics::JointState& target = waypoints_[seg_idx + 1];
  const kinematics::JointState& cur = current_joint_;

  // 返回“归一化段误差” = max_j(err_j / tol_j)：
  //   <= 1.0 等价于该段所有主导关节各自达标（逐关节 AND 语义），
  //   修正原 max(err) <= max(tol) 会让松容差放过紧关节的漏洞。
  switch (seg_idx) {
    case 0: {
      // WP1→WP4：swing + boom 逐关节达标 + 高度门控
      if (seg0_height_gate_ && !IsBucketAboveTruck()) {
        return 1e6;  // 铲斗未高于卡车上表面，阻止完成
      }
      const double swing_ratio =
          ShortestAngularDistanceDeg(Rad2Deg(cur.swing), Rad2Deg(target.swing)) /
          std::max(seg0_swing_tolerance_deg_, 1e-6);
      const double boom_ratio =
          std::abs(Rad2Deg(cur.boom - target.boom)) /
          std::max(seg0_boom_tolerance_deg_, 1e-6);
      return std::max(swing_ratio, boom_ratio);
    }
    case 1: {
      // WP4→WP5：仅判断回转
      return ShortestAngularDistanceDeg(Rad2Deg(cur.swing), Rad2Deg(target.swing)) /
             std::max(seg1_swing_tolerance_deg_, 1e-6);
    }
    default: {
      // WP5→WP6（最终卸载段）：完成双判据（满足其一即完成，均允许过冲）——
      //   条件1：实际铲斗关节角 ≥ 规划卸载角 − seg2_bucket_pre_deg_（差该提前量到位即完成）；
      //   条件2：铲斗姿态角(boom+arm+bucket) ≥ seg2_attitude_done_deg_（张开越过阈值即完成）。
      //   返回值 <=1.0 表示达标；未达标时取两条件中更接近达标的剩余比例，用
      //   seg2_bucket_tolerance_deg_ 归一化并整体 +1，保证 >1.0（完成阈值），便于日志观察。
      const double bkt_remaining_deg =
          Rad2Deg(target.bucket) - Rad2Deg(cur.bucket);  // >0：尚未开启到规划卸载角
      const double attitude_deg = Rad2Deg(cur.boom + cur.arm + cur.bucket);
      const bool bucket_done = bkt_remaining_deg <= seg2_bucket_pre_deg_;
      const bool attitude_done = attitude_deg >= seg2_attitude_done_deg_;
      if (bucket_done || attitude_done) return 0.0;      // 任一判据达标（含过冲）→ 完成
      const double scale = std::max(seg2_bucket_tolerance_deg_, 1e-6);
      const double bucket_ratio = bkt_remaining_deg / scale;
      const double attitude_ratio =
          (seg2_attitude_done_deg_ - attitude_deg) / scale;  // >0：姿态角尚未到阈值
      return 1.0 + std::min(bucket_ratio, attitude_ratio);
    }
  }
}

double DumpTrajectoryNode::TruckTopHeight() const {
  return truck_pose_.center_z - waypoint_params_.truck_height_offset;
}

bool DumpTrajectoryNode::IsBucketAboveTruck() const {
  if (!bucket_pos_valid_) {
    ROS_WARN_THROTTLE(2.0,
                      "[dump_traj] waiting for joint feedback (bucket FK)...");
    return false;
  }
  if (!truck_pose_valid_) {
    ROS_WARN_THROTTLE(2.0,
                      "[dump_traj] waiting for truck pose (center_z)...");
    return false;
  }
  return bucket_height_ > (TruckTopHeight() + bucket_clear_margin_m_);
}

bool DumpTrajectoryNode::IsArmDeploySafe(double& z_min_path,
                                        double& r_max_path) const {
  z_min_path = 1e9;
  r_max_path = -1e9;
  // 数据未就绪 → 不放行（保守）：arm 继续冻结在起点角，等下一帧重试
  if (!bucket_pos_valid_ || !truck_pose_valid_) {
    ROS_WARN_THROTTLE(2.0, "[dump_traj] arm deploy check waiting for FK/truck "
                           "pose, withheld");
    return false;
  }
  if (waypoints_.size() < 2) return false;

  // 路径：arm 从 Phase1 当前指令角 → WP4.arm；boom 取实测值（与门控同源，且实测
  // 滞后于指令 → 预测高度偏低，属保守方向）。
  const double arm_from_deg = Rad2Deg(seg0_phase1_cmd_.arm);
  const double arm_to_deg = Rad2Deg(waypoints_[1].arm);
  const int samples = std::max(2, seg0_arm_deploy_path_samples_);

  // bucket 必须【复刻 Phase1 的逐帧单向姿态保持】而不能固定为实测值（见 TimerCallback）：
  //   bucket_ref = clamp(attitude_target − boom − arm)，仅当 boom+arm+bucket_ref ≥ target
  //   时生效（单向，不反向张斗）。
  // 这一点直接决定结论的正负号：姿态锁定 A=−180° 后 Lt·sin(A)=0，斗齿对高度零贡献，
  //   z = Lb·sin(boom) + La·sin(boom+arm)，dz/darm = La·cos(boom+arm)，
  //   变号点在 arm = −90° − boom（boom=40.5° → −130.5°）→ 常规工况打出 arm 是【抬升】
  //   齿尖（+1.8m 量级），可主动弥补跨越厢帮的高度余量；若误按 bucket 恒定采样，会
  //   得到完全相反的“先降后升、谷底在 arm≈−85°、会跌破门控”结论（终点差达 2.0m），
  //   把有效的抬升动作误拦死。
  const double att_target_rad = Deg2Rad(bucket_attitude_target_deg_);
  const double bkt_lo_rad = Deg2Rad(waypoint_params_.bucket_limit_lower_deg);
  const double bkt_hi_rad = Deg2Rad(waypoint_params_.bucket_limit_upper_deg);

  kinematics::JointState q = current_joint_;
  double bucket_ref_rad = current_joint_.bucket;  // 姿态保持的“上一帧参考角”
  double z_start = 0.0;
  double z_end = 0.0;
  int z_argmin_idx = 0;
  for (int i = 0; i < samples; ++i) {
    const double t = static_cast<double>(i) / static_cast<double>(samples - 1);
    q.arm = Deg2Rad(arm_from_deg + t * (arm_to_deg - arm_from_deg));
    // 单向姿态保持：与 TimerCallback 同一判据、同一限位裁剪
    if (q.boom + q.arm + bucket_ref_rad >= att_target_rad) {
      bucket_ref_rad = std::clamp(att_target_rad - q.boom - q.arm,
                                  bkt_lo_rad, bkt_hi_rad);
    }
    q.bucket = bucket_ref_rad;
    const auto pose = solver_->swing_center_forward(q);
    if (i == 0) z_start = pose.z;
    if (i == samples - 1) z_end = pose.z;
    if (pose.z < z_min_path) {
      z_min_path = pose.z;
      z_argmin_idx = i;
    }
    r_max_path = std::max(r_max_path, std::hypot(pose.x, pose.y));
  }
  // 谷底位置：0 = 单调抬升（打出全程抬高齿尖）、samples-1 = 单调下降、中间 = 存在下探谷
  const bool z_monotonic_rise = (z_argmin_idx == 0);

  const double gate_thr = TruckTopHeight() + bucket_clear_margin_m_;
  const bool height_ok = z_min_path > gate_thr;

  // 半径豁免：外扩厢帮近边 = 回转中心→厢中心距离 − 厢体径向半宽 − (斗半宽+间隙)。
  // 厢体径向半宽保守取 min(L,W)/2：厢长轴垂直连线时径向尺寸=W（min 正好）；
  // 长轴平行连线时径向尺寸=L，min 会低估豁免范围（偏安全）。
  bool radius_ok = false;
  double near_edge = 0.0;
  if (seg0_arm_deploy_radius_exempt_) {
    const double d = std::hypot(truck_pose_.center_x, truck_pose_.center_y);
    const double half_radial =
        0.5 * std::min(waypoint_params_.truck_box_length,
                       waypoint_params_.truck_box_width);
    const double outset = 0.5 * waypoint_params_.bucket_width +
                          waypoint_params_.bucket_wall_clearance;
    near_edge = d - half_radial - outset;
    radius_ok = (r_max_path < near_edge);
  }

  // 日志：放行时打一次 INFO（紧接着就会触发 deploy）； withheld 时每帧会被
  // 重复调用，必须节流防刷屏
  if (height_ok || radius_ok) {
    ROS_INFO("[dump_traj] arm deploy path check ALLOW: arm %.2f->%.2f deg "
             "(%d samples, attitude-hold model), z %.3f -> min %.3f -> end %.3f m "
             "[%s, gain %+.3f] vs gate %.3f ? %s | r_max=%.3fm < near_edge "
             "%.3fm ? %s",
             arm_from_deg, arm_to_deg, samples, z_start, z_min_path, z_end,
             z_monotonic_rise ? "monotonic rise" : "has dip", z_end - z_start,
             gate_thr, height_ok ? "yes" : "no", r_max_path, near_edge,
             radius_ok ? "yes" : "no");
  } else {
    ROS_WARN_THROTTLE(2.0,
                      "[dump_traj] arm deploy WITHHELD: path z_min=%.3fm <= gate "
                      "%.3fm AND r_max=%.3fm >= near_edge %.3fm (arm %.2f->%.2f "
                      "deg, z %.3f->%.3f %s); waiting boom higher or radius shrink",
                      z_min_path, gate_thr, r_max_path, near_edge, arm_from_deg,
                      arm_to_deg, z_start, z_end,
                      z_monotonic_rise ? "rise" : "dip");
  }
  return height_ok || radius_ok;
}

bool DumpTrajectoryNode::StartGateBoost() {
  const auto& limits = solver_->limits();
  const double bo_deg = Rad2Deg(current_joint_.boom);
  const double bo_target =
      std::min(bo_deg + gate_boost_boom_deg_, limits.boom_upper);
  const double delta = bo_target - bo_deg;
  if (delta < 1e-3) {
    return false;  // boom 已达上限，无法再抬升
  }
  // arm 反向联动保持铲斗姿态（Δarm = -Δboom），限位优先
  const double ar_target =
      std::max(limits.arm_lower,
               std::min(limits.arm_upper, Rad2Deg(current_joint_.arm) - delta));

  boost_target_ = current_joint_;
  boost_target_.boom = Deg2Rad(bo_target);
  boost_target_.arm = Deg2Rad(ar_target);
  boost_cmd_ = current_joint_;
  boost_start_time_ = ros::Time::now();
  phase_ = DumpPhase::kGateBoost;

  ROS_INFO("[dump_traj] gate timeout (%.1fs), auto boost %d/%d: "
           "boom %.1f -> %.1f deg",
           gate_timeout_sec_, gate_boost_count_ + 1, gate_max_boost_count_,
           bo_deg, bo_target);
  return true;
}

void DumpTrajectoryNode::AdvanceToNextSegment() {
  // 检查是否需要铲斗高度门控
  if (current_seg_idx_ == bucket_clear_seg_idx_) {
    current_seg_idx_++;
    // 立即检测：如果铲斗已经高于卡车，直接通过不停等
    if (IsBucketAboveTruck()) {
      ROS_INFO("[dump_traj] segment %d gate pre-cleared (height=%.2fm > %.2fm), "
               "proceeding immediately",
               current_seg_idx_ - 1, bucket_height_,
               TruckTopHeight() + bucket_clear_margin_m_);
      // 不清空两路历史缓存，保留速度估计（允许平滑过渡）
      if (current_seg_idx_ >= total_segments_) {
        PublishTrajectoryFrame(waypoints_.back(), false);
        phase_ = DumpPhase::kDone;
        reporter_.ReportFinishFlag(1.0);
        visualizer_.ClearSegmentTrajectory();
      } else {
        phase_ = DumpPhase::kPlanNextSegment;
      }
    } else {
      ROS_INFO("[dump_traj] segment %d done, entering bucket-clear gate "
               "(need height > %.2fm)",
               current_seg_idx_ - 1,
               TruckTopHeight() + bucket_clear_margin_m_);
      // 门控等待期间清空两路历史缓存（停止后速度为0）
      vel_estimator_.Clear();
      gate_hold_cmd_ = current_joint_;  // 锁存当前姿态，门控期间恒定发布
      gate_start_time_ = ros::Time::now();
      phase_ = DumpPhase::kWaitBucketClear;
    }
    return;
  }

  current_seg_idx_++;

  if (current_seg_idx_ >= total_segments_) {
    // 所有段完成
    PublishTrajectoryFrame(waypoints_.back(), false);
    phase_ = DumpPhase::kDone;
    reporter_.ReportFinishFlag(1.0);
    visualizer_.ClearSegmentTrajectory();
    ROS_INFO("[dump_traj] all segments complete, done");
  } else {
    // 进入下一段规划
    ROS_INFO("[dump_traj] advance to segment %d/%d (WP%d->WP%d), planning next",
             current_seg_idx_, total_segments_,
             current_seg_idx_ + 1, current_seg_idx_ + 2);
    phase_ = DumpPhase::kPlanNextSegment;
  }
}

void DumpTrajectoryNode::ComputeWaypointTangents() {
  const size_t n = waypoints_.size();
  wp_tangents_.assign(n, kinematics::JointState{});

  if (n < 3) return;

  // 用 Catmull-Rom 差分计算内部航路点切线
  for (size_t i = 1; i + 1 < n; ++i) {
    double dt = segment_times_[i - 1] + segment_times_[i];  // t_{i+1} - t_{i-1}
    if (dt < 1e-9) continue;

    // 门控点（WP4，idx=bucket_clear_seg_idx_+1）改为“条件飞越”：切线按 Catmull-Rom
    // 非零计算，使门控满足时 Seg0→WP4→Seg1 速度 C1 连续（不再在 WP4 停稳归零）；
    // 高度不足时的“停住/boost”由运行时状态机（CheckSegmentProgress 飞越分支每帧查 +
    // AdvanceToNextSegment 兜底）处理，而非在此把切线写死为 0。
    wp_tangents_[i].swing =
        (waypoints_[i + 1].swing - waypoints_[i - 1].swing) / dt;
    wp_tangents_[i].boom =
        (waypoints_[i + 1].boom - waypoints_[i - 1].boom) / dt;
    wp_tangents_[i].arm =
        (waypoints_[i + 1].arm - waypoints_[i - 1].arm) / dt;
    wp_tangents_[i].bucket =
        (waypoints_[i + 1].bucket - waypoints_[i - 1].bucket) / dt;
  }
  // 端点 WP1(idx=0) 和 WP6(idx=n-1) 保持 0（起停静止）
}

bool DumpTrajectoryNode::IsFlythroughWaypoint(int wp_idx) const {
  const int n = static_cast<int>(waypoints_.size());
  // 内部点（非首非尾）→ 飞越点：指令位置/速度连续、不停稳。
  // 门控点 WP4（idx=bucket_clear_seg_idx_+1）也纳入飞越——门控改为在 Seg0 回转途中
  // 连续检测（CheckSegmentProgress 飞越分支每帧查 + AdvanceToNextSegment 兜底），
  // 满足则连续过渡不停稳、不足则立即停/boost，故此处不再排除门控点。
  return wp_idx >= 1 && wp_idx <= n - 2;
}

// ==================== 工具方法 ====================

bool DumpTrajectoryNode::CheckInputsValid() {
  if (!swing_valid_) {
    ROS_WARN("[dump_traj] /Swing_topic not received, abort");
    return false;
  }
  if (!joints_valid_) {
    ROS_WARN("[dump_traj] /joints_angle not received, abort");
    return false;
  }
  if (!truck_pose_valid_) {
    ROS_WARN("[dump_traj] /truck_center_unloadpoint not received, abort");
    return false;
  }
  return true;
}

bool DumpTrajectoryNode::ValidateWaypointsJointLimits() {
  const auto& limits = solver_->limits();
  bool all_ok = true;

  // 单个关节校验：超限 clamp；修正量超阈值 → 上游不可信，标记终止。
  // abort_on_exceed=false 时只 clamp+WARN 不终止：用于 bucket——铲斗姿态偏差
  // 几度对卸载影响小，且中间航路点铲斗常略超限位（如 -140→-135，fix 5.3°），
  // 不应因此让整个卸载规划失败、流程卡死。boom/arm 仍保留 abort（大幅超限意味
  // 着 IK 解根本不可达，臂架姿态错误严重，必须拦下）。
  auto clamp_joint = [&](double& q_rad, double lo, double hi,
                         size_t wp_idx, const char* name,
                         bool abort_on_exceed) {
    const double deg = Rad2Deg(q_rad);
    if (deg >= lo && deg <= hi) return;
    const double clamped = std::max(lo, std::min(hi, deg));
    const double fix = std::abs(clamped - deg);
    if (abort_on_exceed && fix > waypoint_clamp_abort_deg_) {
      ROS_ERROR("[dump_traj] WP%zu %s=%.1f deg out of [%.1f, %.1f], "
                "clamp fix %.1f deg > abort threshold %.1f deg",
                wp_idx + 1, name, deg, lo, hi, fix,
                waypoint_clamp_abort_deg_);
      all_ok = false;
    } else {
      ROS_WARN("[dump_traj] WP%zu %s=%.1f deg out of [%.1f, %.1f], "
               "clamped to %.1f (fix %.1f deg%s)",
               wp_idx + 1, name, deg, lo, hi, clamped, fix,
               abort_on_exceed ? "" : ", bucket tolerated");
    }
    q_rad = Deg2Rad(clamped);
  };

  for (size_t i = 0; i < waypoints_.size(); ++i) {
    auto& q = waypoints_[i];
    clamp_joint(q.boom, limits.boom_lower, limits.boom_upper, i, "boom", true);
    clamp_joint(q.arm, limits.arm_lower, limits.arm_upper, i, "arm", true);
    clamp_joint(q.bucket, limits.bucket_lower, limits.bucket_upper, i, "bucket",
                false);
  }

  return all_ok;
}

void DumpTrajectoryNode::PublishTrajectoryFrame(
    const kinematics::JointState& q, bool running) {
  geometry_msgs::Pose msg;
  // Position.x: running(1) / done(0)
  msg.position.x = running ? 1.0 : 0.0;
  msg.position.y = 0.0;
  msg.position.z = 0.0;
  // Orientation.x/y/z/w = swing/boom/arm/bucket (deg)
  // swing 回包到 [0°, 360°)，处理展开后超出范围的情况
  msg.orientation.x = WrapTo360Deg(Rad2Deg(q.swing));
  msg.orientation.y = Rad2Deg(q.boom);
  msg.orientation.z = Rad2Deg(q.arm);
  msg.orientation.w = Rad2Deg(q.bucket);
  pub_trajectory_.publish(msg);

  // 可视化：当前指令臂架姿态（随指令帧高频发布）
  visualizer_.PublishExcavator(solver_->geometry(), q);
}

void DumpTrajectoryNode::StopExecution() {
  if (phase_ != DumpPhase::kIdle && phase_ != DumpPhase::kDone) {
    PublishTrajectoryFrame(current_joint_, false);
    phase_ = DumpPhase::kIdle;
    reporter_.ReportFinishFlag(0.0);  // 外部撤销：卸载未成功完成
    visualizer_.ClearSegmentTrajectory();
    ROS_INFO("[dump_traj] execution stopped");
  }
}

}  // namespace dump_trajectory_planner

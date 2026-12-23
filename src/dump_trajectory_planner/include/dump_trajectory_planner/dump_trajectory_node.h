#pragma once

/// @file dump_trajectory_node.h
/// @brief 卸载阶段关节空间轨迹规划与执行节点（在线规划版，简化 4 航路点）。
///
/// 采用基于航路点的在线规划方案：
///   - 激活时生成 WP1/WP4/WP5/WP6 四个关键航路点
///   - Seg0(WP1→WP4): boom + swing 双阶跃 + 高度门控 + PCHIP 平滑收尾的两阶段策略
///   - Seg1(WP4→WP5): PCHIP 插值，回转到卸载方位（完成=播完+swing 到位；boom 保持不下降）
///   - Seg2(WP5→WP6): PCHIP 插值，最终卸载姿态（完成=铲斗角≥规划−提前量 或 姿态角≥阈值，OR）
///   - Seg0 Phase1→Phase2 跳转看 boom 带容差到位（若 arm deploy 已触发则额外等它走完）；
///     高度门控不阻塞入口，由 Phase2 宽限期后每帧检查与段边界检查兜底
///   - Seg0 斗杆「条件打出」(arm deploy)：boom 到位后经 IsArmDeploySafe() 路径级预检放行，
///     再限速追赶 WP4.arm，消除 Phase1 的 arm 空窗期
///   - 全部插值统一使用 PCHIP（保形，无超调）
///
/// 触发协议：
///   /Sys_SeqAction          (std_msgs/Float64) data==4.0 触发卸载阶段（在线轨迹执行）
///   /Sys_SUn_FlagUnloadPlan (std_msgs/Float64) data==1.0 触发预校验（卸载点分布+航路点计算，
///                            只算不发轨迹；成功后发 /Sys_unloadPlanFinish=1）
///
/// 输入话题：
///   /truck_center_unloadpoint   (geometry_msgs/Quaternion) x/y=卡车近点(base系,m) w=RTK方位角(deg)
///   /truck_center_unloadpoint_2 (geometry_msgs/Quaternion) x/y=卡车远点(base系,m)，用于动态卸载点选取(可选)
///   /Sys_SUn_BucketNumber       (std_msgs/Float64)         data=当前装载斗数，决定选取最远/中间/最近卸载点
///   /joints_angle               (geometry_msgs/Quaternion) x/y/z=boom/arm/bucket (deg)
///   /heading2swing_topic        (std_msgs/Float32)         data=swing (deg)
///
/// 输出话题：
///   /RefDeviceTraj_Unload (geometry_msgs/Pose)   执行指令流（本类直发）
///     Orientation.x/y/z/w = swing/boom/arm/bucket (deg)
///     Position.x = 1.0 执行中 / 0.0 阶段结束
///   /Sys_RUn_UnloadPointSequence (std_msgs/Float32MultiArray)  离线轨迹序列（本类直发，
///     适配原程序节点，后续可能移除）：预校验成功后发布 2000x5 列优先一维数组（latched）
///   其余状态/统计/适配类话题（/Swing_topic、/RealBktPosXYZ、/UPFeasible、
///   /loadTraj_*、/Sys_RUn_UnloadEndAngle、/Sys_unloadPlanFinish、
///   /Sys_RUn_FlagUnloadExcuteFinish、/UT_PlanningPulse_topic）统一由
///   StatusReporter 发布，协议详见 status_reporter.h。

#include <memory>
#include <vector>

#include <ros/ros.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Quaternion.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Float64.h>

#include <kinematics/kinematics.hpp>

#include "dump_trajectory_planner/dump_feasibility.h"
#include "dump_trajectory_planner/dump_visualizer.h"
#include "dump_trajectory_planner/status_reporter.h"
#include "dump_trajectory_planner/velocity_estimator.h"
#include "dump_trajectory_planner/waypoint_generator.h"

namespace dump_trajectory_planner {

/// 卸载执行阶段（在线规划状态机）
enum class DumpPhase {
  kIdle,              // 空闲等待
  kPlanNextSegment,   // 在线规划当前段局部轨迹
  kExecutingSegment,  // 逐帧发布当前段轨迹
  kWaitBucketClear,   // 等待铲斗高于卡车上表面（段间门控）
  kGateBoost,         // 门控超时后自动 boom 提升小段
  kDone               // 完成
};

class DumpTrajectoryNode {
 public:
  DumpTrajectoryNode(ros::NodeHandle& nh, ros::NodeHandle& pnh);

 private:
  // ==================== 初始化 ====================
  void LoadParams();
  void SetupTopics();

  // ==================== 订阅回调 ====================
  void ActivateCallback(const std_msgs::Float64::ConstPtr& msg);
  void PlanUnloadPointCallback(const std_msgs::Float64::ConstPtr& msg);
  void TruckPoseCallback(const geometry_msgs::Quaternion::ConstPtr& msg);
  void TruckPoseFarCallback(const geometry_msgs::Quaternion::ConstPtr& msg);
  // 卡车 RTK 航向角专用话题 /truck_center_point（四元数，w=RTK 航向角 α）
  void TruckRtkHeadingCallback(const geometry_msgs::Quaternion::ConstPtr& msg);
  void BucketNumberCallback(const std_msgs::Float64::ConstPtr& msg);
  void JointsAngleCallback(const geometry_msgs::Quaternion::ConstPtr& msg);
  void SwingCallback(const std_msgs::Float32::ConstPtr& msg);

  // ==================== 定时器 ====================
  void TimerCallback(const ros::TimerEvent& event);

  // ==================== 在线规划方法 ====================
  /// @brief 为当前段生成局部轨迹（基于实际关节角）
  void PlanCurrentSegment();

  /// 段推进判定结果
  enum class SegResult {
    kContinue,  // 继续执行当前段
    kComplete,  // 当前段完成，推进到下一段
    kEnterGate  // 段超时且铲斗高度门控未达标 → 转入高度门控（boost 重试/耗尽终止）
  };

  /// @brief 判定当前段推进结果（反馈驱动 + 超时兜底）
  SegResult CheckSegmentProgress();

  /// @brief 按段索引计算“归一化段误差” = max_j(err_j/tol_j)（逐关节达标判据）
  /// <=1.0 即该段所有主导关节各自达标；seg0=swing+boom, seg1=swing,
  /// seg2=铲斗角≥规划−提前量 或 姿态角(boom+arm+bucket)≥阈值（双判据 OR，允许过冲）
  double ComputeSegError(int seg_idx) const;

  /// @brief 重算卡车航向 truck_pose_.yaw_rad：
  ///   优先用「近点→远点」连线方向（两点均为 base/下车体系坐标，
  ///   β = atan2(far.y−near.y, far.x−near.x)，归一到 [0,360)，
  ///   与 forward=(cosβ,sinβ) 约定一致，即 forward 由 near 指向 far）；
  ///   远点未收到或两点重合时回退 RTK 方位角换算 β=(180−α) mod 360。
  ///   同时置 truck_yaw_from_line_ 标记航向来源（true=连线，false=RTK α）。
  void RecomputeTruckYaw();

  /// @brief 卡车框顶高（base 系, m）= 卡车 RTK 中心高 center_z − truck_height_offset
  /// （与 waypoint_generator 中 WP4 框高计算逻辑一致，动态随 RTK 高度变化）
  double TruckTopHeight() const;

  /// @brief 检查铲斗是否高于卡车框顶（齿尖高 > 框顶高 + 裕量）
  bool IsBucketAboveTruck() const;

  /// @brief Seg0 斗杆「条件打出」安全判据（路径级预检）。
  ///
  /// 对 arm 从当前 Phase1 指令角到 WP4.arm 的路径采样 FK：boom 取实测值，bucket
  /// 【复刻 Phase1 的逐帧单向姿态保持】（bucket_ref = clamp(A − boom − arm)，仅当
  /// boom+arm+bucket_ref ≥ A 时生效）。取全程最低齿尖高 z_min_path 与最大水平半径
  /// r_max_path，放行条件（满足其一）：
  ///   1) z_min_path > TruckTopHeight() + bucket_clear_margin_m_（全程不破门控）；
  ///   2) 半径豁免：r_max_path < 外扩厢帮近边（齿尖未进入帮的方位，高度无关）。
  ///
  /// ⚠️ 姿态保持建模直接决定结论的正负号：A=−180° 时 Lt·sin(A)=0（斗齿对高度零贡献），
  /// z = Lb·sin(boom) + La·sin(boom+arm)，dz/darm = La·cos(boom+arm)，变号点在
  /// arm = −90° − boom（boom=40.5° → −130.5°）→ 常规工况打出 arm 是【抬升】齿尖
  /// （实测 +1.8m 量级），能主动弥补跨越厢帮的高度余量；若误按 bucket 恒定采样，会
  /// 得到相反的“谷底在 arm≈−85°、下探跌破门控”结论（终点差达 2.0m）而误拦死 deploy。
  /// 仍保留「路径最低值」判据：低 boom（<25°）或过度卷收未锁姿态时确有小幅下探，
  /// 若只校终态，途中跌破门控会触发 StartGateBoost 的 arm 反向内收与打出动作对抗。
  /// @param[out] z_min_path 路径最低齿尖高 (m, base 系)
  /// @param[out] r_max_path 路径最大齿尖水平半径 (m, 相对回转中心)
  /// @return true=允许打出
  bool IsArmDeploySafe(double& z_min_path, double& r_max_path) const;

  /// @brief 启动门控自动 boom 提升小段（boom 抬升 + arm 联动保姿态）
  /// @return false=boom 已达上限无法提升，调用方应终止卸载
  bool StartGateBoost();

  /// @brief 推进到下一段或完成
  void AdvanceToNextSegment();

  /// @brief 计算各航路点的目标切线（Catmull-Rom，门控点/端点为0）
  void ComputeWaypointTangents();

  /// @brief 判断某航路点是否为“飞越点”（内部非门控点）。
  /// 飞越点处指令位置/速度保持连续、不停稳（整段卸载平滑过渡）；
  /// 首点、门控点、末点为“停止点”（实时到位 + 确认保持，可停）。
  bool IsFlythroughWaypoint(int wp_idx) const;

  /// @brief 动态卸载点选取：在近点与远点之间生成候选，验证可达性，按斗数选取
  /// @param[out] fr 选中点的可行性结果（含 unload_joint）
  /// @return true=选取成功（unload_point_ 已更新）；false=无候选可达
  bool SelectUnloadPoint(FeasibilityResult& fr);

  /// @brief 预校验公共流程：输入校验→卸载点选取→可达性→航路点生成→限位校验→
  ///        统计量/终点角发布→段时长/切线计算→可视化。只算不发执行轨迹。
  /// @return true=预校验通过（waypoints_ 已缓存）；false=任一环节失败
  bool PlanWaypoints();

  /// @brief 发布离线轨迹序列 /Sys_RUn_UnloadPointSequence（适配原程序节点，后续可能移除）。
  /// 2000x5 列优先 reshape 成一维 Float32MultiArray：
  ///   row0 = 计算成功标志（5 列全 1）；row1..1999 = 轨迹（前4列 swing/boom/arm/bucket deg，
  ///   第5列段标志）；航路点 PCHIP 插值到实际时长，不足补末点。
  void PublishOfflineSequence();

  // ==================== 工具方法 ====================
  bool CheckInputsValid();

  /// @brief 校验航路点关节限位，超限则 clamp
  /// @return true=在限位内，或修正量 ≤ waypoint_clamp_abort_deg_（已 clamp 容错）；
  ///         false=修正量超过阈值（上游航路点不可信），调用方应终止激活
  bool ValidateWaypointsJointLimits();

  /// @brief 发布执行指令帧（/RefDeviceTraj_Unload，含 swing 回包与首帧零速头）
  void PublishTrajectoryFrame(const kinematics::JointState& q, bool running);
  void StopExecution();

  /// @brief 由当前关节角 FK 计算铲斗齿尖坐标，更新门控高度并上报 /RealBktPosXYZ
  /// 需 swing 与 joints 两路反馈均有效（FK 需要全部 4 关节角）
  void UpdateBucketPos();

  // ==================== 成员变量 ====================
  ros::NodeHandle& nh_;
  ros::NodeHandle& pnh_;

  // ---- 运动学求解器 ----
  std::unique_ptr<kinematics::KinematicsSolver> solver_;

  // ---- 组件 ----
  StatusReporter reporter_;       // 状态/统计/适配类话题统一出口
  VelocityEstimator vel_estimator_;  // 双路关节速度估计（段间平滑）
  DumpVisualizer visualizer_;     // RViz 联调可视化（卡车包络/臂架/回转圆/轨迹/状态文本）

  // 订阅
  ros::Subscriber sub_activate_;
  ros::Subscriber sub_plan_unload_point_;  // /Sys_SUn_FlagUnloadPlan（预校验）
  ros::Subscriber sub_truck_pose_;
  ros::Subscriber sub_truck_pose_far_;   // /truck_center_unloadpoint_2（卡车远点）
  ros::Subscriber sub_truck_rtk_;        // /truck_center_point（卡车 RTK 航向角 α）
  ros::Subscriber sub_bucket_number_;    // /Sys_SUn_BucketNumber（装载斗数）
  ros::Subscriber sub_joints_angle_;
  ros::Subscriber sub_swing_;

  // 发布（仅执行指令流，其余见 StatusReporter）
  ros::Publisher pub_trajectory_;   // /RefDeviceTraj_Unload
  ros::Publisher pub_unload_seq_;   // /Sys_RUn_UnloadPointSequence（离线序列，适配原程序）

  // 定时器
  ros::Timer timer_;

  // ---- 参数 ----
  FeasibilityParams feasibility_params_;
  WaypointParams waypoint_params_;
  double publish_rate_hz_ = 10.0;
  double total_timeout_sec_ = 30.0;

  // 段完成判定：各段独立容差（仅检查主导关节，deg）
  double seg0_swing_tolerance_deg_ = 5.0;       // WP1→WP4：回转
  double seg0_boom_tolerance_deg_ = 5.0;        // WP1→WP4：动臂
  bool seg0_height_gate_ = true;                // WP1→WP4：是否同时要求铲斗高于卡车上表面
  double seg0_phase2_gate_grace_sec_ = 2.0;     // Phase2 启动后宽限期(s)：期内每帧门控不判，允许 boom 先 PCHIP 抬升
  ros::Time seg0_phase2_start_time_;            // Phase2 启动时刻（宽限期计算基准）
  double seg1_swing_tolerance_deg_ = 5.0;       // WP4→WP5：swing 到位阈值（播完后条件飞越等待用）
  double seg2_bucket_tolerance_deg_ = 20.0;     // WP5→WP6：未达标时日志归一化尺度（非完成阈值）
  // Seg2 完成双判据（满足其一即完成，均允许过冲）：
  double seg2_bucket_pre_deg_ = 5.0;            // 条件1：实际铲斗关节角 ≥ 规划卸载角 − 该提前量
  double seg2_attitude_done_deg_ = -60.0;       // 条件2：姿态角(boom+arm+bucket) ≥ 该阈值
  double segment_timeout_factor_ = 2.0;    // 段超时倍率（段时间 × 该值）
  int segment_confirm_frames_ = 3;         // 段完成需连续确认帧数（防抖）
  int seg0_confirm_frames_ = 8;            // Seg0 专用确认帧数（覆盖 boom 阶跃后臂架液压振荡模态）
  double bucket_clear_margin_m_ = 0.3;     // 铲斗需超出卡车上表面的裕量 (m)
  int bucket_clear_seg_idx_ = 0;           // 哪一段完成后触发铲斗高度门控（默认段0即WP1→WP4完成后）
  double waypoint_clamp_abort_deg_ = 5.0;  // 限位校验 clamp 修正量超过该值则终止激活 (deg)
  double offline_seq_dt_sec_ = 0.01;       // 离线轨迹序列采样步长 (s)

  // 门控自动提升参数
  double gate_timeout_sec_ = 4.0;          // 门控等待超时 (s)，超时自动追加 boom 提升
  double gate_boost_boom_deg_ = 3.0;       // 每次自动提升的 boom 角度 (deg)
  double gate_boost_tolerance_deg_ = 1.0;  // boost 完成判定容差 (deg)，必须 < gate_boost_boom_deg_，否则首帧即误判完成
  int gate_max_boost_count_ = 3;           // 最大自动提升次数，超过则终止卸载

  // ---- Seg0 两阶段策略参数 ----
  double seg0_switch_threshold_deg_ = 3.0; // boom 显著抬升判定阈(deg)：boom 抬升量 ≥ seg0_min_step_factor_×该值 才启用 Seg0 两阶段；Phase1→Phase2 跳转已改为 boom 带容差到位，不再用该值
  double seg0_phase1_swing_dps_ = 15.0;    // Phase1 复合回转指令速率(deg/s)：boom 随动举升期间 swing 向 WP4 回转的速率（独立可调，实际受泵流量限制会滞后）
  double seg0_min_step_factor_ = 2.0;      // 小行程退化因子：boom 抬升量 < 该值×切换阈值 时退化为单段 PCHIP
  double seg0_swing_offset_deg_ = 15.0;    // swing Phase1 阶跃偏移角(deg)：目标 = WP4.swing − 偏移（沿回转方向）
  double seg0_boom_pchip_start_cof_ = 0.5; // Phase1 boom 阶跃"中间角"比例∈[0,1]：mid = WP1.boom + cof·(WP4.boom − WP1.boom)；boom 阶跃到 mid 后立即并行 PCHIP 到 WP4.boom（与 swing 阶跃同步，不等 swing 到位）
  double bucket_attitude_target_deg_ = -180.0;  // 铲斗姿态角目标（boom+arm+bucket）单一真源：Seg0 Phase1 逐帧维持 + 航路点生成侧 AdjustBucketByAttitude 共用

  // ---- Seg0 斗杆条件打出（arm deploy）参数 ----
  // 目的：消除 Phase1 的 arm 空窗期（原设计 arm 全程冻结在起点角）。
  // 触发：boom 到位（带连续帧确认）后，经 IsArmDeploySafe 路径级预检放行，
  //       再以限速追赶（非硬阶跃）把 arm 送到 WP4.arm。
  bool seg0_arm_deploy_enable_ = true;         // 总开关：false 时 arm 在 Phase1 保持起点角（原行为）
  double seg0_arm_deploy_dps_ = 18.0;          // 限速打出速率(deg/s)：替代硬阶跃，防阀口冲击与抢泵流量
  int seg0_arm_deploy_path_samples_ = 12;      // 路径采样点数：arm∈[当前,WP4.arm] 逐点 FK
  bool seg0_arm_deploy_on_boom_arrived_ = true; // true=boom 到位(带确认)后打出；false=boom「即将到位」(≤seg0_boom_soon_deg_)即打出（与 boom 举升并行，抢泵流量风险高）
  double seg0_boom_soon_deg_ = 8.0;            // 「boom 即将到位」阈值(deg)，仅 on_boom_arrived=false 时生效
  bool seg0_arm_deploy_radius_exempt_ = true;  // 半径豁免：外伸路径最大齿尖半径 < 外扩厢帮近边时，不要求高度过门控

  // ---- 铲斗条件开斗（bucket conditional open）----
  // 目的：门控通过后（Seg1 起），一旦 swing 对正卡车中心（误差 < 阈值），即刻限速开斗；
  //       若 swing 偏离出阈值范围，立即冻结 bucket 保持当前位置（防洒料）；
  //       回到范围内自动恢复。相比等到 Seg2 才开斗，大幅提前卸料时机。
  bool bucket_open_enable_ = true;             // 总开关
  double bucket_open_swing_thr_deg_ = 8.0;     // swing 对正阈值(deg)：|swing − truck_center_swing| ≤ thr 时允许开斗
  double bucket_open_dps_ = 25.0;              // 开斗限速(deg/s)：总行程 ~109°，约 4.4s 开完

  // ---- 铲斗条件开斗状态 ----
  bool bucket_open_active_ = false;            // 已触发开斗（含暂停中）
  bool bucket_open_done_ = false;              // bucket 已到达目标角
  bool bucket_open_paused_ = false;              // 当前因 swing 偏离而暂停
  double bucket_open_cmd_rad_ = 0.0;           // 当前 bucket 指令角(rad)，暂停时冻结

  // ---- 状态机 ----
  DumpPhase phase_ = DumpPhase::kIdle;

  // ---- 全局计时 ----
  ros::Time execution_start_time_;

  // ---- 段执行追踪 ----
  int current_seg_idx_ = 0;                // 当前执行段索引（0-based）
  int total_segments_ = 0;                 // 总段数
  ros::Time seg_start_time_;               // 当前段开始时间
  std::vector<double> segment_times_;      // 各段预期时长 (s)
  double seg_planned_time_ = 0.0;          // 当前段在线实际规划时长 (s)，超时判据取其与标称段时长的较大者
  int confirm_count_ = 0;                  // 段完成连续确认计数（防抖）

  // ---- 航路点缓存 ----
  std::vector<kinematics::JointState> waypoints_;  // WP1,WP4,WP5,WP6
  std::vector<kinematics::JointState> wp_tangents_; // 各航路点目标切线 (rad/s)

  // ---- 当前段局部轨迹 ----
  std::vector<kinematics::JointState> seg_trajectory_;
  size_t seg_frame_idx_ = 0;

  // ---- Seg0 两阶段状态 ----
  bool seg0_phase1_complete_ = false;      // Phase 1 是否完成进入 Phase 2：跳转条件=(|实测boom−WP4.boom|≤seg0_boom_tolerance_deg_ 且 arm_ready)（或 Phase1 超时兜底强跳）；arm_ready = deploy 未启用/未触发/已走完
  kinematics::JointState seg0_phase1_cmd_; // Phase 1 指令：boom=阶跃到中间角后并行 PCHIP 抬升, arm=冻结起点角或 deploy 限速追赶 WP4.arm, swing=阶跃到"卡车附近"(WP4−offset), bucket 维持姿态
  double seg0_phase1_timeout_sec_ = 0.0;   // Phase 1 独立超时(s)=(max(boom行程/seg0_boom_vel_dps, swing行程/seg0_phase1_swing_dps) + arm行程/seg0_arm_deploy_dps)×factor；arm deploy 属 boom 到位后的串行追加故用加法；超时强制进 Phase2（防卡死兜底）
  // Phase1 boom 阶跃目标：mid = WP1.boom + cof·(WP4.boom − WP1.boom)，与 swing 进度解耦。
  // boom 阶跃到 mid 后立即沿 seg0_p1_boom_traj_ 并行 PCHIP 到 WP4.boom（不等 swing 到位）；
  // Phase2 从实测 boom 续接收尾（此时差≈0）。
  double seg0_p1_boom_mid_rad_ = 0.0;      // Phase1 boom 阶跃目标角（中间角，rad）
  std::vector<kinematics::JointState> seg0_p1_boom_traj_;  // Phase1 boom 并行 PCHIP 轨迹（mid→WP4.boom，按发布率采样）
  double seg0_p1_boom_time_sec_ = 0.0;     // 上述 PCHIP 时长(s) = |WP4.boom − mid| / seg0_boom_vel_dps
  // boom PCHIP 启动时机：等待实测 boom 到达 mid 附近（阈值内）后再开始播放 PCHIP，
  // 避免液压响应延迟期间参考轨迹已超前实际位置导致跟踪偏差累积。
  double seg0_boom_pchip_threshold_deg_ = 8.0;  // boom 到达 mid 的跟踪阈值(deg)：|实测−mid| ≤ 该值时启动 PCHIP
  double seg0_boom_pchip_timeout_sec_ = 3.0;    // 等待超时兜底(s)：超时后强制启动 PCHIP（防死等）
  bool seg0_boom_pchip_started_ = false;        // PCHIP 是否已启动
  ros::Time seg0_boom_pchip_start_time_;        // PCHIP 实际启动时刻（采样基准）

  // ---- Seg0 斗杆条件打出状态 ----
  bool seg0_arm_deploy_active_ = false;    // deploy 已触发：arm 正按 seg0_arm_deploy_dps_ 限速追赶 WP4.arm
  bool seg0_arm_deploy_done_ = false;      // arm 指令已到达 WP4.arm（Phase1→Phase2 跳转与衔接判据用）
  int seg0_boom_arrived_count_ = 0;        // boom 到位连续帧计数（防单帧反馈噪声误触发 deploy）
  ros::Time seg0_arm_deploy_time_;         // deploy 触发时刻（日志统计用）
  double seg0_phase2_grace_eff_sec_ = 0.0; // Phase2 门控宽限期实际生效值：
                                           // deploy 已走完 → = seg0_phase2_gate_grace_sec_（arm 在 Phase2 内恒平，
                                           //   且姿态保持下打出 arm 本就把齿尖抬升 ~1.8m，无需额外宽限）；
                                           // deploy 被预检拦下 → = max(配置值, Phase2 时长)：此时预检已判定沿 arm
                                           //   路径 z_min ≤ gate（低 boom / 未锁姿态的下探工况），Phase2 首帧把 arm
                                           //   一次打到 WP4 会重现该下探，宽限期须覆盖整段，否则途中破门控触发
                                           //   boost 的 arm 反向内收、与外伸指令对抗。高度安全由段边界
                                           //   （AdvanceToNextSegment）兜底必判保证。

  // ---- 门控自动提升状态 ----
  ros::Time gate_start_time_;              // 进入门控（或上次提升完成）的时刻
  int gate_boost_count_ = 0;               // 本次卸载已自动提升次数
  kinematics::JointState boost_cmd_;       // 提升小段当前指令位姿
  kinematics::JointState boost_target_;    // 提升小段目标位姿
  ros::Time boost_start_time_;             // 提升小段开始时刻
  kinematics::JointState gate_hold_cmd_;   // 进入门控时锁存的指令位姿（等待期间恒定发布，防止液压保压沉降被逐帧追认）

  // ---- 输入缓存 ----
  Point3 unload_point_;
  bool unload_valid_ = false;

  // ---- 动态卸载点选取 ----
  Point3 unload_point_far_;                // 卡车远点（/truck_center_unloadpoint_2）
  bool unload_far_valid_ = false;
  bool rtk_heading_valid_ = false;       // 已从 /truck_center_point 收到 RTK 航向角 α
  bool truck_yaw_from_line_ = false;       // 航向来源标记：true=近点→远点连线，false=RTK α 回退
  int bucket_number_ = 0;                  // 当前装载斗数（/Sys_SUn_BucketNumber）
  bool bucket_number_valid_ = false;
  bool unload_selector_enable_ = true;     // 是否启用动态选取（false 时回退单点；单点模式亦可生成候选）
  int unload_candidates_count_ = 21;       // 候选点数量（中心沿航向外伸展开，由远及近）
  int unload_bucket_far_count_ = 3;        // 前 N 斗选最远可达点
  int unload_bucket_mid_count_ = 3;        // 接下来 N 斗选中间可达点
  int unload_bucket_near_count_ = 2;       // 最后 N 斗选最近可达点，超出默认选中间
  // 候选生成：方向解耦（近/远点只算航向）+ 外伸距离参数化
  double unload_extension_m_ = 2.2;        // 中心沿航向外伸距离 (m)，自动 clamp 到 L/2-inset
  double unload_extension_inset_m_ = 0.3;  // 纵向内缩裕量 (m)，防候选出框
  double candidate_far_dense_exp_ = 2.5;   // 远端密集指数（1=线性等间距）

  // 候选点可视化缓存（SelectUnloadPoint 填充，PlanWaypoints 发布到 dump_viz/candidates）
  UnloadCandidateViz unload_cand_viz_;

  // ---- 规划溯源（调试可视化用，PlanWaypoints 每次填充）----
  std::string last_plan_trigger_;              // "PRECHECK"(SUn=1) / "ACTIVATE"(SeqAction=4)
  ros::Time last_plan_time_;                   // 最近一次成功规划的时刻
  kinematics::JointState last_plan_wp1_joint_; // 规划触发瞬间的 current_joint_（=WP1 来源快照）
  EntryPointDebug last_entry_dbg_;             // 最近一次回转圆策略中间量

  // 卡车位姿：从 /truck_center_unloadpoint 获取
  // x/y=卡车中心(base系,m)，w=RTK方位角α(deg)
  // 卸载点取卡车中心 x/y，z=0
  // 内部存 base 系 yaw β = (180 − α) mod 360 (rad)
  TruckPose truck_pose_;
  bool truck_pose_valid_ = false;

  // 实时关节角（rad）：swing 独立话题，boom/arm/bucket 合并话题
  kinematics::JointState current_joint_;
  bool swing_valid_ = false;
  bool joints_valid_ = false;

  // 铲斗齿尖位置（由关节角 FK 实时计算，见 UpdateBucketPos）
  double bucket_height_ = 0.0;             // 齿尖 z (m)，门控判据
  bool bucket_pos_valid_ = false;
};

}  // namespace dump_trajectory_planner

#pragma once

/// @file angle_utils.h
/// @brief 角度换算、归一化与 swing 展开工具函数（纯 C++，无 ROS 依赖）。
///
/// 统一承载节点层与航路点生成层共用的角度工具，重点处理回转关节
/// 0°/360° 跨界问题（展开、最短角距、回包）。

#include <vector>

#include <kinematics/kinematics.hpp>

namespace dump_trajectory_planner {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

inline double Deg2Rad(double d) { return d * kPi / 180.0; }
inline double Rad2Deg(double r) { return r * 180.0 / kPi; }

/// 将弧度归一化到 (-π, π]
double NormalizeRadToPi(double rad);

/// 最短角距离 (deg)，返回值 ∈ [0, 180]
double ShortestAngularDistanceDeg(double a_deg, double b_deg);

/// b 相对 a 的有符号最短角差 (deg)，返回值 ∈ (-180, 180]
/// 用于将 swing 角度沿最短路径展开，避免 0°/360° 跨界时方向错误
double SignedShortestDiffDeg(double a_deg, double b_deg);

/// 角度回包到 [0°, 360°)
double WrapTo360Deg(double deg);

/// 航路点序列 swing 角度展开：保证相邻点差值 ≤ π（处理 0°/360° 跨越）
void UnwrapSwingSequence(std::vector<kinematics::JointState>& waypoints);

/// 两关节状态的最大关节角误差 (deg)，swing 使用最短角距离
double MaxJointErrorDeg(const kinematics::JointState& a,
                        const kinematics::JointState& b);

/// 计算卡车 base 系航向 β (deg，归一到 [0,360)）。
///
/// 优先用「近点→远点」连线方向：β = atan2(far.y−near.y, far.x−near.x)，
/// 与 forward=(cosβ,sinβ) 约定一致（forward 由 near 指向 far）。
/// 近点与远点坐标必须均为挖机下车体（base）系。
/// 远点无效（far_valid=false）或两点几乎重合（连线长 ≤ min_line_len）时，
/// 回退 RTK 方位角换算 β = (360 − α) mod 360（α 北0顺时针，base 系 x北y西）。
///
/// @param near_x,near_y  近点 base 系坐标 (m)
/// @param far_x,far_y    远点 base 系坐标 (m)
/// @param far_valid      远点是否已收到
/// @param rtk_alpha_deg  RTK 方位角 α (deg，北0顺时针)
/// @param from_line      [out, 可空] 航向来源：true=连线，false=RTK 回退
/// @param min_line_len   连线最小有效长度 (m)，低于此值视为重合
/// @return 卡车航向 β (deg, [0,360))
double ComputeTruckHeadingBetaDeg(double near_x, double near_y,
                                  double far_x, double far_y,
                                  bool far_valid, double rtk_alpha_deg,
                                  bool* from_line = nullptr,
                                  double min_line_len = 1e-6);

}  // namespace dump_trajectory_planner

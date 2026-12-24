#pragma once

/// @file angle_utils.h
/// @brief 角度换算、归一化与最短角差工具（纯 C++，无 ROS 依赖）。
///
/// 重点处理回转关节 0°/360° 跨界问题（归一化、有符号最短角差、无符号最短角距）。

namespace smooth_trajectory_planner {

constexpr double kPi = 3.14159265358979323846;

inline double Deg2Rad(double d) { return d * kPi / 180.0; }
inline double Rad2Deg(double r) { return r * 180.0 / kPi; }

/// 将角度归一化到 [0, 360)
double NormalizeAngle(double angle);

/// b 相对 a 的有符号最短角差 (deg)，返回值 ∈ (-180, 180]
/// 用于 swing 沿最短路径展开，避免 0°/360° 跨界时方向错误
double SignedShortestDiffDeg(double a_deg, double b_deg);

/// 两角之间的无符号最短角距 (deg)，返回值 ∈ [0, 180]
double ShortestAngularDistanceDeg(double a_deg, double b_deg);

/// 计算卡车 base 系航向 β (deg，归一到 [0,360))。与 dump_trajectory_planner 一致：
/// 优先「近点→远点」连线 β=atan2(far.y−near.y, far.x−near.x)（两点均为 base 系）；
/// 远点无效（far_valid=false）或两点几乎重合（连线长 ≤ min_line_len）时，
/// 回退 RTK 方位角换算 β=(360−α) mod 360（α 北0顺时针，base 系 x北y西）。
/// @param from_line [out,可空] 航向来源：true=连线，false=RTK 回退
/// @param min_line_len 连线最小有效长度 (m)，低于此值视为重合
double ComputeTruckHeadingBetaDeg(double near_x, double near_y,
                                  double far_x, double far_y,
                                  bool far_valid, double rtk_alpha_deg,
                                  bool* from_line = nullptr,
                                  double min_line_len = 1e-6);

}  // namespace smooth_trajectory_planner

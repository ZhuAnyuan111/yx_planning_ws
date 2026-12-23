#include "dump_trajectory_planner/angle_utils.h"

#include <algorithm>
#include <cmath>

namespace dump_trajectory_planner {

double NormalizeRadToPi(double rad) {
  while (rad > kPi) rad -= kTwoPi;
  while (rad <= -kPi) rad += kTwoPi;
  return rad;
}

double ShortestAngularDistanceDeg(double a_deg, double b_deg) {
  return std::abs(SignedShortestDiffDeg(a_deg, b_deg));
}

double SignedShortestDiffDeg(double a_deg, double b_deg) {
  double d = std::fmod(b_deg - a_deg, 360.0);
  if (d > 180.0) d -= 360.0;
  if (d < -180.0) d += 360.0;
  return d;
}

double WrapTo360Deg(double deg) {
  deg = std::fmod(deg, 360.0);
  if (deg < 0.0) deg += 360.0;
  return deg;
}

void UnwrapSwingSequence(std::vector<kinematics::JointState>& waypoints) {
  for (size_t i = 1; i < waypoints.size(); ++i) {
    double diff = waypoints[i].swing - waypoints[i - 1].swing;
    diff = NormalizeRadToPi(diff);
    waypoints[i].swing = waypoints[i - 1].swing + diff;
  }
}

double MaxJointErrorDeg(const kinematics::JointState& a,
                        const kinematics::JointState& b) {
  double err = 0.0;
  // swing：使用最短角距离，处理 0°/360° 边界
  err = std::max(err, ShortestAngularDistanceDeg(Rad2Deg(a.swing),
                                                 Rad2Deg(b.swing)));
  err = std::max(err, std::abs(Rad2Deg(a.boom - b.boom)));
  err = std::max(err, std::abs(Rad2Deg(a.arm - b.arm)));
  err = std::max(err, std::abs(Rad2Deg(a.bucket - b.bucket)));
  return err;
}

double ComputeTruckHeadingBetaDeg(double near_x, double near_y,
                                  double far_x, double far_y,
                                  bool far_valid, double rtk_alpha_deg,
                                  bool* from_line, double min_line_len) {
  double beta_deg;
  bool used_line = false;
  const double dx = far_x - near_x;
  const double dy = far_y - near_y;
  if (far_valid && std::hypot(dx, dy) > min_line_len) {
    // 近点→远点连线方向（两点均为 base 系，atan2 直接给出 base 系航向）
    beta_deg = Rad2Deg(std::atan2(dy, dx));
    used_line = true;
  } else {
    // 回退：RTK 方位角 α（北0顺时针）→ base 系（x北y西）航向 β = (360 − α)
    beta_deg = 360.0 - rtk_alpha_deg;
  }
  if (from_line != nullptr) *from_line = used_line;
  return WrapTo360Deg(beta_deg);
}

}  // namespace dump_trajectory_planner

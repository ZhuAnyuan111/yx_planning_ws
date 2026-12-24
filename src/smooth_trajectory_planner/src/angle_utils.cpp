#include "smooth_trajectory_planner/angle_utils.h"

#include <cmath>

namespace smooth_trajectory_planner {

double NormalizeAngle(double angle) {
  angle = std::fmod(angle, 360.0);
  if (angle < 0.0) angle += 360.0;
  return angle;
}

double SignedShortestDiffDeg(double a_deg, double b_deg) {
  double d = std::fmod(b_deg - a_deg, 360.0);
  if (d > 180.0) d -= 360.0;
  if (d < -180.0) d += 360.0;
  return d;
}

double ShortestAngularDistanceDeg(double a_deg, double b_deg) {
  return std::abs(SignedShortestDiffDeg(a_deg, b_deg));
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
  return NormalizeAngle(beta_deg);
}

}  // namespace smooth_trajectory_planner

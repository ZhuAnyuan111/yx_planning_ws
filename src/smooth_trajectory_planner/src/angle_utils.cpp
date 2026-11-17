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

void ComputeTruckHeadingDeg(double rtk_alpha_deg, double near_x, double near_y,
                            bool has_far, double far_x, double far_y,
                            double& beta_deg, bool& from_line) {
  if (has_far) {
    const double dx = far_x - near_x;
    const double dy = far_y - near_y;
    if (std::abs(dx) > 1e-6 || std::abs(dy) > 1e-6) {
      beta_deg = NormalizeAngle(Rad2Deg(std::atan2(dy, dx)));
      from_line = true;
      return;
    }
  }
  beta_deg = NormalizeAngle(180.0 - rtk_alpha_deg);
  from_line = false;
}

}  // namespace smooth_trajectory_planner

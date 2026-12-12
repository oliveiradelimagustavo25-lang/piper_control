#ifndef MY_ROBOT_COMMANDER__GRASP_DEPTH_HPP_
#define MY_ROBOT_COMMANDER__GRASP_DEPTH_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace my_robot_commander
{
// The upright cylindrical envelope also fits inside a box with unknown yaw. The point is
// relative to the observed centre, and the direction is the unit approach axis (+Z of the grasp).
inline std::optional<double> graspDepthAlongChord(const std::array<double, 3> & point,
  const std::array<double, 3> & axis, double radius, double half_height, double fraction)
{
  if (!(fraction > 0 && fraction < 1) || !std::isfinite(radius) || !std::isfinite(half_height) ||
    radius <= 0 || half_height <= 0 ||
    !std::all_of(point.begin(), point.end(), [](double value) {return std::isfinite(value);}) ||
    !(std::abs(std::hypot(axis[0], axis[1], axis[2]) - 1.0) < 1e-6) || axis[2] >= -1e-9)
  {
    return std::nullopt;
  }

  double entry = (half_height - point[2]) / axis[2];
  double exit = (-half_height - point[2]) / axis[2];
  const double a = axis[0] * axis[0] + axis[1] * axis[1];
  const double c = point[0] * point[0] + point[1] * point[1] - radius * radius;
  if (a < 1e-12) {
    if (c >= 0) {return std::nullopt;}
  } else {
    const double b = point[0] * axis[0] + point[1] * axis[1];
    const double discriminant = b * b - a * c;
    if (!(discriminant > 0)) {return std::nullopt;}
    const double span = std::sqrt(discriminant);
    entry = std::max(entry, (-b - span) / a);
    exit = std::min(exit, (-b + span) / a);
  }
  // Tolerate a small surface/pose measurement error, not an interior seed or a remote intersection.
  constexpr double surface_tolerance = 0.003;
  const double depth = entry + fraction * (exit - entry);
  if (!(entry < exit && std::abs(entry) <= surface_tolerance && depth > 0 && std::isfinite(depth))) {
    return std::nullopt;
  }
  return depth;
}

// Convert a downward insertion from a trusted top face to a Z offset from the object centre.
inline std::optional<double> graspHeightFromTop(double height, double insertion)
{
  if (!std::isfinite(height) || !(insertion > 0 && insertion < height)) {
    return std::nullopt;
  }
  return 0.5 * height - insertion;
}
}  // namespace my_robot_commander

#endif  // MY_ROBOT_COMMANDER__GRASP_DEPTH_HPP_

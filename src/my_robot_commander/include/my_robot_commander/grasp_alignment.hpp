#ifndef MY_ROBOT_COMMANDER__GRASP_ALIGNMENT_HPP_
#define MY_ROBOT_COMMANDER__GRASP_ALIGNMENT_HPP_

#include <cmath>
#include <optional>

#include <tf2/LinearMath/Vector3.hpp>

namespace my_robot_commander
{
// Center the contact along the fingers' horizontal transverse axis only. Preserve
// the candidate's height and its position along the horizontal opening axis.
inline std::optional<tf2::Vector3> alignGraspTransverseXY(
  const tf2::Vector3 & tcp, const tf2::Vector3 & center, const tf2::Vector3 & opening,
  double max_shift)
{
  const auto planar_norm = std::hypot(opening.x(), opening.y());
  if (!std::isfinite(tcp.length2()) || !std::isfinite(center.length2()) ||
    !std::isfinite(opening.length2()) || planar_norm < 1e-6 ||
    !std::isfinite(max_shift) || max_shift < 0.0)
  {
    return std::nullopt;
  }
  const tf2::Vector3 transverse(-opening.y() / planar_norm, opening.x() / planar_norm, 0.0);
  const auto shift = transverse.dot(center - tcp);
  if (!std::isfinite(shift) || std::abs(shift) > max_shift) {return std::nullopt;}
  return tcp + transverse * shift;
}
}  // namespace my_robot_commander

#endif  // MY_ROBOT_COMMANDER__GRASP_ALIGNMENT_HPP_

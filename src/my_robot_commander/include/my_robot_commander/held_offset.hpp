#ifndef MY_ROBOT_COMMANDER__HELD_OFFSET_HPP_
#define MY_ROBOT_COMMANDER__HELD_OFFSET_HPP_

#include <cmath>
#include <optional>
#include <vector>

#include <tf2/LinearMath/Transform.hpp>

namespace my_robot_commander
{
struct HeldOffsetSample
{
  double stamp;
  tf2::Vector3 offset;  // TCP -> object centre, expressed in the tool frame.
  double object_rise = 0.0;
  double tcp_rise = 0.0;  // Both rises are in base-frame Z, relative to the original pick.
};

struct StableHeldOffset
{
  HeldOffsetSample previous;
  HeldOffsetSample latest;
};

enum class HeldLiftEvidence { UNKNOWN, LIFTED, AT_SOURCE_HEIGHT };

inline HeldLiftEvidence heldLiftEvidence(
  const StableHeldOffset & estimate, double min_rise, double height_tolerance)
{
  if (!std::isfinite(min_rise) || !std::isfinite(height_tolerance) ||
    height_tolerance < 0 || min_rise <= height_tolerance)
  {
    return HeldLiftEvidence::UNKNOWN;
  }
  bool lifted = true, at_source_height = true;
  for (const auto * sample : {&estimate.previous, &estimate.latest}) {
    if (!std::isfinite(sample->tcp_rise) || !std::isfinite(sample->object_rise) ||
      sample->tcp_rise < min_rise)
    {
      return HeldLiftEvidence::UNKNOWN;
    }
    lifted &= sample->object_rise >= min_rise &&
      std::abs(sample->object_rise - sample->tcp_rise) <= min_rise;
    at_source_height &= std::abs(sample->object_rise) <= height_tolerance;
  }
  if (lifted) {return HeldLiftEvidence::LIFTED;}
  return at_source_height ? HeldLiftEvidence::AT_SOURCE_HEIGHT : HeldLiftEvidence::UNKNOWN;
}

inline bool finiteOffset(const tf2::Vector3 & value)
{
  return std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
}

inline tf2::Vector3 heldOffsetInTool(
  const tf2::Transform & base_to_tool, const tf2::Vector3 & tool_to_tcp,
  const tf2::Vector3 & centre_in_base)
{
  // The TF origin is link6, not the TCP. Apply the calibrated translation in tool coordinates.
  return base_to_tool.inverse() * centre_in_base - tool_to_tcp;
}

// Require a fresh latest sample; allow the preceding sample twice that age only as a
// consistency check, never as the applied estimate. Moving-camera observations are comparable
// only after transforming each centre into the tool frame at its own acquisition stamp.
inline std::optional<StableHeldOffset> stableHeldOffset(
  const std::vector<HeldOffsetSample> & samples, double now, double carrying_since,
  double max_age, double max_spread, const tf2::Vector3 & expected, double gate)
{
  if (!std::isfinite(now) || !std::isfinite(carrying_since) ||
    !std::isfinite(max_age) || max_age <= 0 ||
    !std::isfinite(max_spread) || max_spread < 0 || !finiteOffset(expected) ||
    !std::isfinite(gate) || gate < 0)
  {
    return std::nullopt;
  }
  std::optional<HeldOffsetSample> previous, latest;
  for (const auto & sample : samples) {
    const double age = now - sample.stamp;
    if (!std::isfinite(sample.stamp) || sample.stamp <= carrying_since ||
      age < 0 || age > 2 * max_age || !finiteOffset(sample.offset) ||
      (sample.offset - expected).length() > gate ||
      (latest && sample.stamp <= latest->stamp))
    {
      continue;
    }
    previous = latest;
    latest = sample;
  }
  if (!previous || !latest || now - latest->stamp > max_age ||
    (latest->offset - previous->offset).length() > max_spread)
  {
    return std::nullopt;
  }
  return StableHeldOffset{*previous, *latest};
}

inline std::optional<tf2::Vector3> correctedPlacementXY(
  const tf2::Vector3 & original_put, const tf2::Quaternion & placement_rotation,
  const tf2::Vector3 & measured_local_offset, const tf2::Vector3 & expected_world_offset,
  double max_correction)
{
  if (!finiteOffset(original_put) || !finiteOffset(measured_local_offset) ||
    !finiteOffset(expected_world_offset) || !std::isfinite(max_correction) || max_correction < 0 ||
    !std::isfinite(placement_rotation.length2()) ||
    std::abs(placement_rotation.length2() - 1.0) > 1e-6)
  {
    return std::nullopt;
  }
  // Rotate BEFORE projecting: local Z can contribute to world X/Y for an inclined wrist.
  auto residual = tf2::quatRotate(placement_rotation, measured_local_offset) - expected_world_offset;
  residual.setZ(0);
  if (residual.length() > max_correction) {return std::nullopt;}
  return original_put - residual;  // Original target height/clearance are exactly unchanged.
}
}  // namespace my_robot_commander
#endif  // MY_ROBOT_COMMANDER__HELD_OFFSET_HPP_

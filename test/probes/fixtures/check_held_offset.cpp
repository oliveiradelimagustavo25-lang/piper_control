// Standalone arithmetic regression: compile with the production include path and tf2 headers.
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

#include "my_robot_commander/held_offset.hpp"

using namespace my_robot_commander;

static void near(const tf2::Vector3 & actual, const tf2::Vector3 & expected)
{
  assert((actual - expected).length() < 1e-10);
}

int main()
{
  const tf2::Vector3 calibration(0, 0, 0.132), offset(0.01, -0.002, -0.008);
  for (const double yaw : {0.0, M_PI / 2, M_PI}) {
    tf2::Quaternion q;
    q.setRPY(0.2, M_PI, yaw);
    const tf2::Transform pose(q, tf2::Vector3(0.37, 0.10, 0.20));
    const auto object = pose * (calibration + offset);
    near(heldOffsetInTool(pose, calibration, object), offset);
  }
  const std::vector<HeldOffsetSample> pair{{9.7, offset}, {9.9, offset}};
  const auto estimate = stableHeldOffset(pair, 10.0, 8.0, 0.5, 0.003, offset, 0.02);
  assert(estimate);
  near(*estimate, offset);
  assert(!stableHeldOffset({{9.9, offset}, {9.9, offset}}, 10, 8, .5, .003, offset, .02));
  assert(!stableHeldOffset({{8.9, offset}, {9.9, offset}}, 10, 8, .5, .003, offset, .02));
  assert(!stableHeldOffset({{9.2, offset}, {9.3, offset}}, 10, 8, .5, .003, offset, .02));
  const auto newest = offset + tf2::Vector3(.001, 0, 0);
  const auto contextual = stableHeldOffset({{9.3, offset}, {9.9, newest}},
    10, 8, .5, .003, offset, .02);
  assert(contextual);
  near(*contextual, newest);  // The older sample checks consistency, not the applied position.
  assert(!stableHeldOffset({{10.1, offset}, {10.2, offset}}, 10, 8, .5, .003, offset, .02));
  assert(!stableHeldOffset(pair, 10, 9.95, .5, .003, offset, .02));
  assert(!stableHeldOffset(pair, 10, 8, -.5, .003, offset, .02));
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  assert(!stableHeldOffset({{9.7, offset}, {9.9, {nan, 0, 0}}}, 10, 8, .5, .003, offset, .02));
  assert(!stableHeldOffset({{9.7, offset}, {9.9, offset + tf2::Vector3(.03, 0, 0)}},
    10, 8, .5, .003, offset, .02));
  assert(!stableHeldOffset({{9.7, offset}, {9.9, offset + tf2::Vector3(.004, 0, 0)}},
    10, 8, .5, .003, offset, .02));

  const tf2::Vector3 put(.37, .10, .025);
  for (const double yaw : {0.0, M_PI / 2, M_PI}) {
    tf2::Quaternion q;
    q.setRPY(0, M_PI, yaw);
    const auto original_world = tf2::quatRotate(q, offset);
    const auto moved_local = offset + tf2::Vector3(.012, .005, .004);
    auto expected_shift = tf2::quatRotate(q, moved_local) - original_world;
    expected_shift.setZ(0);
    const auto corrected = correctedPlacementXY(put, q, moved_local, original_world, .02);
    assert(corrected);
    near(*corrected, put - expected_shift);
    assert(corrected->z() == put.z());
    near(put, tf2::Vector3(.37, .10, .025));  // Never change the caller's target.
  }
  // Project AFTER rotation: a tool-Z residual is horizontal under a 90-degree pitched wrist.
  tf2::Quaternion inclined;
  inclined.setRPY(0, M_PI / 2, 0);
  const auto projected = correctedPlacementXY(put, inclined, {0, 0, .005}, {0, 0, 0}, .01);
  assert(projected);
  near(*projected, put - tf2::Vector3(.005, 0, 0));
  assert(!correctedPlacementXY(put, inclined, {0, 0, .03}, {0, 0, 0}, .01));
  assert(!correctedPlacementXY(put, inclined, {nan, 0, 0}, {0, 0, 0}, .01));
  assert(!correctedPlacementXY(put, {0, 0, 0, 0}, offset, {0, 0, 0}, .01));
  std::cout << "Production held-offset arithmetic regressions passed\n";
}

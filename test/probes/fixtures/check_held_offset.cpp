// Standalone arithmetic regression: compile with the production include path and tf2 headers.
#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>

#include "my_robot_commander/grasp_alignment.hpp"
#include "my_robot_commander/grasp_depth.hpp"
#include "my_robot_commander/held_offset.hpp"

using namespace my_robot_commander;

static void near(const tf2::Vector3 & actual, const tf2::Vector3 & expected)
{
  assert((actual - expected).length() < 1e-10);
}

static void checkGraspAlignment()
{
  const tf2::Vector3 center(.32, -.04, .015);
  const tf2::Vector3 horizontal_opening(.6, .8, 0), transverse(-.8, .6, 0);
  const tf2::Vector3 opening(.6, .8, .2);  // Inclined wrist: shift must still be horizontal.
  const auto aligned = center + .003 * horizontal_opening + tf2::Vector3(0, 0, .01);
  const auto tcp = aligned + .012 * transverse;
  for (const auto & axis : {opening, -opening}) {  // Equivalent rolls must agree.
    const auto corrected = alignGraspTransverseXY(tcp, center, axis, .015);
    assert(corrected);
    near(*corrected, aligned);
    assert(corrected->z() == tcp.z());
  }
  const auto unchanged = alignGraspTransverseXY(aligned, center, opening, .015);
  assert(unchanged);
  near(*unchanged, aligned);
  assert(!alignGraspTransverseXY(tcp, center, opening, .011));
  assert(!alignGraspTransverseXY(tcp, center, {0, 0, 1}, .015));
  const auto nan = std::numeric_limits<double>::quiet_NaN();
  assert(!alignGraspTransverseXY(tcp, {nan, 0, 0}, opening, .015));
  assert(!alignGraspTransverseXY(tcp, center, opening, nan));
}

static void checkGraspDepth()
{
  const std::array<double, 3> down{0, 0, -1};
  auto verify = [](std::optional<double> actual, double expected) {
    assert(actual && std::abs(*actual - expected) < 1e-9);
  };
  for (const double h : {.010, .030, .060}) {
    verify(graspDepthAlongChord({0, 0, h / 2}, down, .015, h / 2, .6), .6 * h);
  }
  verify(graspHeightFromTop(.030, .6 * .030), -.003);  // 18 mm from the top.
  verify(graspHeightFromTop(.030, .005), .010);        // Same top, 5 mm fallback.
  verify(graspHeightFromTop(.004, .6 * .004), -.0004);
  assert(!graspHeightFromTop(.004, .005));             // Fixed depth exceeds the height.
  assert(!graspHeightFromTop(.030, .030));
  assert(!graspHeightFromTop(.030, 0.0));
  assert(!graspHeightFromTop(.030, std::numeric_limits<double>::infinity()));
  assert(!graspHeightFromTop(std::numeric_limits<double>::quiet_NaN(), .005));
  verify(graspDepthAlongChord({.012, 0, .015}, {-.6, 0, -.8}, .015, .015, .6), .0225);
  verify(graspDepthAlongChord({.014, 0, .015}, {.6, 0, -.8}, .015, .015, .6), .001);
  assert(!graspDepthAlongChord({.020, 0, .015}, down, .015, .015, .6)); // Vertical miss.
  assert(!graspDepthAlongChord({.015, 0, .015}, down, .015, .015, .6)); // Tangent to the side.
  assert(!graspDepthAlongChord({0, 0, -.020}, down, .015, .015, .6)); // Behind the seed.
  assert(!graspDepthAlongChord({0, 0, .006}, down, .015, .015, .6)); // Seed too deep.
  assert(!graspDepthAlongChord({0, 0, .023}, down, .015, .015, .6)); // Remote entry.
  assert(!graspDepthAlongChord({0, 0, .015}, {0, 0, -2}, .015, .015, .6));
  assert(!graspDepthAlongChord({0, 0, .015}, down, .015, .015, 1.0));
  assert(!graspDepthAlongChord({0, 0, .015}, down, .015, .015,
    std::numeric_limits<double>::quiet_NaN()));
}

int main()
{
  checkGraspDepth();
  checkGraspAlignment();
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
  near(estimate->latest.offset, offset);
  using Lift = HeldLiftEvidence;
  auto lift = *estimate;
  assert(heldLiftEvidence(lift, .015, .003) == Lift::UNKNOWN);  // Neither rose.
  lift.previous.tcp_rise = lift.latest.tcp_rise = .040;
  lift.previous.object_rise = -.0001;
  lift.latest.object_rise = .001;
  assert(heldLiftEvidence(lift, .015, .003) == Lift::AT_SOURCE_HEIGHT);
  lift.latest.object_rise = .039;
  assert(heldLiftEvidence(lift, .015, .003) == Lift::UNKNOWN);  // One frame is not enough.
  lift.previous.object_rise = .038;
  assert(heldLiftEvidence(lift, .015, .003) == Lift::LIFTED);
  lift.previous.object_rise = lift.latest.object_rise = .017;
  assert(heldLiftEvidence(lift, .015, .003) == Lift::UNKNOWN);  // Did not follow enough of the lift.
  assert(heldLiftEvidence(lift, .003, .003) == Lift::UNKNOWN);  // Motion not distinguishable from tolerance.
  assert(!stableHeldOffset({{9.9, offset}, {9.9, offset}}, 10, 8, .5, .003, offset, .02));
  assert(!stableHeldOffset({{8.9, offset}, {9.9, offset}}, 10, 8, .5, .003, offset, .02));
  assert(!stableHeldOffset({{9.2, offset}, {9.3, offset}}, 10, 8, .5, .003, offset, .02));
  const auto newest = offset + tf2::Vector3(.001, 0, 0);
  const auto contextual = stableHeldOffset({{9.3, offset}, {9.9, newest}},
    10, 8, .5, .003, offset, .02);
  assert(contextual);
  near(contextual->latest.offset, newest);  // Never average an older position into the correction.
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
  std::cout << "Production grasp depth, alignment and held-offset arithmetic regressions passed\n";
}

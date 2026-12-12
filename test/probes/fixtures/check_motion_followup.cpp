// Standalone regression: compile the production motion-policy header without ROS.
#include <cassert>
#include <iostream>

#include "my_robot_commander/motion_result.hpp"

using namespace my_robot_commander;

static void checkMotionFollowup()
{
  using R = MotionResult;
  using F = MotionFollowup;
  // 成功之后不再有后续动作。
  for (const bool cartesian : {false, true}) {
    for (const bool interrupted : {false, true}) {
      assert(motionFollowup(R::SUCCEEDED, cartesian, interrupted) == F::DONE);
    }
  }
  // 未下发：直线插值失败且取消/中断未发生时才允许改试自由规划。
  assert(motionFollowup(R::NOT_EXECUTED, true, false) == F::RETRY_FREE_PLANNING);
  assert(motionFollowup(R::NOT_EXECUTED, true, true) == F::FAILED);
  assert(motionFollowup(R::NOT_EXECUTED, false, false) == F::FAILED);
  assert(motionFollowup(R::NOT_EXECUTED, false, true) == F::FAILED);
  // 已下发但执行未确认：无论规划方式、是否取消，都不得自动重发。
  for (const bool cartesian : {false, true}) {
    for (const bool interrupted : {false, true}) {
      assert(motionFollowup(R::EXECUTION_UNCONFIRMED, cartesian, interrupted) == F::UNCONFIRMED);
    }
  }
}

int main()
{
  checkMotionFollowup();
  std::cout << "Production motion follow-up policy regressions passed" << std::endl;
  return 0;
}

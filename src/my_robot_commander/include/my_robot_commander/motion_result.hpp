#ifndef MY_ROBOT_COMMANDER__MOTION_RESULT_HPP_
#define MY_ROBOT_COMMANDER__MOTION_RESULT_HPP_

namespace my_robot_commander
{

// 运动调用的三态结果。NOT_EXECUTED 表示没有下发轨迹；EXECUTION_UNCONFIRMED 表示已下发
// 但结果未确认，机械臂可能已移动。
enum class MotionResult { SUCCEEDED, NOT_EXECUTED, EXECUTION_UNCONFIRMED };

// 一次运动失败后能做什么。只有确定未下发、且取消/中断未发生时，才允许改用自由规划重发；
// 已下发但执行未确认时重发会覆盖未知的实际状态。
enum class MotionFollowup { DONE, FAILED, RETRY_FREE_PLANNING, UNCONFIRMED };

inline MotionFollowup motionFollowup(MotionResult result, bool cartesian, bool interrupted)
{
  if (result == MotionResult::SUCCEEDED) {return MotionFollowup::DONE;}
  if (result == MotionResult::EXECUTION_UNCONFIRMED) {return MotionFollowup::UNCONFIRMED;}
  return cartesian && !interrupted ? MotionFollowup::RETRY_FREE_PLANNING : MotionFollowup::FAILED;
}

}  // namespace my_robot_commander

#endif  // MY_ROBOT_COMMANDER__MOTION_RESULT_HPP_

#ifndef MY_ROBOT_COMMANDER__MOTION_CONTROLLER_HPP_
#define MY_ROBOT_COMMANDER__MOTION_CONTROLLER_HPP_

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>

#include "my_robot_commander/motion_result.hpp"

namespace my_robot_commander
{

// 同步运动接口；调用期间需有 executor 处理传入节点的 ROS 回调。
// 同一实例的运动按顺序执行；true 表示轨迹执行成功，不代表已确认夹住物体。
class MotionController
{
public:
  // canReleaseAt 的区分结果：IK 未求出与松爪空间受阻需要不同的候选策略。
  enum class ReleaseCheck { OK, IK_FAILED, BLOCKED };
  using MotionResult = my_robot_commander::MotionResult;

  struct Options
  {
    std::string arm_group = "arm";
    std::string gripper_group = "gripper";
    std::string reference_frame = "base_link";
    std::string end_effector_link;  // 空值沿用 MoveIt 配置。
    std::string gripper_open_target = "open";
    std::string gripper_close_target = "close";
    double velocity_scaling = 0.2;
    double acceleration_scaling = 0.2;
    double planning_time = 5.0;
    double cartesian_step = 0.005;  // m，直线路径插值步长。
    double ik_timeout = 0.2;        // s，单次 IK 求解预算；不代表物理可达边界。
  };

  explicit MotionController(const rclcpp::Node::SharedPtr & node);
  MotionController(const rclcpp::Node::SharedPtr & node, const Options & options);
  ~MotionController();

  MotionController(const MotionController &) = delete;
  MotionController & operator=(const MotionController &) = delete;

  bool canReachPose(const geometry_msgs::msg::PoseStamped & pose);  // IK 粗查，不保证路径可行。
  // Check a transfer goal with the current gripper, attachments, and obstacles; not a path check.
  bool canReachPoseInScene(const geometry_msgs::msg::PoseStamped & pose,
    const moveit_msgs::msg::PlanningScene & scene);
  // 在场景快照中求 IK、检查夹爪开合采样状态；可要求夹爪距非允许碰撞的世界几何有额外净空。
  ReleaseCheck canReleaseAt(const geometry_msgs::msg::PoseStamped & pose,
    const std::vector<double> & closed, const std::vector<double> & released,
    const moveit_msgs::msg::PlanningScene & scene, double world_clearance = 0.0);
  bool moveToNamedTarget(const std::string & name);
  bool moveToJoints(const std::vector<double> & joints);
  bool moveToPose(const geometry_msgs::msg::PoseStamped & pose, bool cartesian = false);
  bool moveToPose(
    const std::array<double, 3> & position, const std::array<double, 3> & rpy,
    bool cartesian = false);
  // 与 moveToPose 相同的运动，但区分未下发与已下发却执行不确认。只有 NOT_EXECUTED 可以
  // 安全改用另一种规划方式；EXECUTION_UNCONFIRMED 时机械臂可能已离开原姿态，不得自动重发。
  MotionResult moveToPoseResult(const geometry_msgs::msg::PoseStamped & pose,
    bool cartesian = false);
  bool moveGripperToNamedTarget(const std::string & name);
  bool moveGripperToJoints(const std::vector<double> & joints);
  // NOT_EXECUTED means no trajectory was submitted; an execution failure may have moved the fingers.
  MotionResult commandGripper(const std::vector<double> & joints);
  bool openGripper();
  bool closeGripper();

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace my_robot_commander
#endif  // MY_ROBOT_COMMANDER__MOTION_CONTROLLER_HPP_

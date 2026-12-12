#include <algorithm>
#include <atomic>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <my_robot_interface/action/pick_place.hpp>
#include <my_robot_interface/action/move_to_named.hpp>
#include <my_robot_interface/msg/detected_object_array.hpp>
#include <my_robot_interface/msg/grasp_candidate.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Matrix3x3.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <shape_msgs/msg/solid_primitive.hpp>

#include "my_robot_commander/grasp_alignment.hpp"
#include "my_robot_commander/grasp_depth.hpp"
#include "my_robot_commander/held_offset.hpp"
#include "my_robot_commander/motion_controller.hpp"
#include "my_robot_commander/pick_place_scene.hpp"

namespace
{
// RViz 使用 +X 开合，Piper 工具使用 +Y 开合，两者的 +Z 都是接近方向。
const tf2::Quaternion tool_to_display(0, 0, std::sqrt(0.5), std::sqrt(0.5));

template<typename T>
T parameter(const rclcpp::Node::SharedPtr & node, const std::string & name, T fallback)
{
  return node->has_parameter(name) ? node->get_parameter(name).get_value<T>() :
         node->declare_parameter<T>(name, fallback);
}

tf2::Vector3 vector3(const std::vector<double> & values)
{
  if (values.size() != 3) {
    throw std::invalid_argument("Expected an xyz or rpy parameter with 3 values");
  }
  return {values[0], values[1], values[2]};
}

// 输入是夹持中心，MoveIt 目标是 link6 原点，两者相差一个旋转后的 TCP 偏移。
geometry_msgs::msg::PoseStamped toolPose(
  const tf2::Vector3 & tcp, const tf2::Quaternion & rotation,
  const tf2::Vector3 & tool_to_tcp, const std::string & frame)
{
  geometry_msgs::msg::PoseStamped result;
  result.header.frame_id = frame;
  const auto origin = tcp - tf2::quatRotate(rotation, tool_to_tcp);
  result.pose.position.x = origin.x();
  result.pose.position.y = origin.y();
  result.pose.position.z = origin.z();
  result.pose.orientation = tf2::toMsg(rotation);
  return result;
}

// 盒子在夹爪局部 Y（闭合方向）上的投影宽度。
double graspWidth(const geometry_msgs::msg::Pose & object,
  const geometry_msgs::msg::Vector3 & dimensions, const tf2::Quaternion & tool_rotation)
{
  tf2::Quaternion object_rotation;
  tf2::fromMsg(object.orientation, object_rotation);
  object_rotation.normalize();
  const tf2::Matrix3x3 relative(tool_rotation.inverse() * object_rotation);
  return std::abs(relative[1][0]) * dimensions.x +
         std::abs(relative[1][1]) * dimensions.y +
         std::abs(relative[1][2]) * dimensions.z;
}

// 长方体绕竖直轴任意偏转时，沿开合轴 u 的最大投影宽度：水平分量取面对角线，
// 竖直分量取高度。用于视觉未给出物体朝向时的保守估计。
double worstCaseWidth(const geometry_msgs::msg::Vector3 & dimensions, const tf2::Vector3 & axis)
{
  return std::hypot(dimensions.x, dimensions.y) * std::hypot(axis.x(), axis.y()) +
         dimensions.z * std::abs(axis.z());
}

double sideError(const tf2::Quaternion & object, const tf2::Quaternion & tool)
{
  const auto axis = tf2::quatRotate(object.inverse() * tool, tf2::Vector3(0, 1, 0));
  return std::acos(std::clamp(std::max(std::abs(axis.x()), std::abs(axis.y())), 0.0, 1.0));
}
}  // namespace

class PickPlaceExecutor
{
  using Action = my_robot_interface::action::PickPlace;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using NamedAction = my_robot_interface::action::MoveToNamed;
  using NamedHandle = rclcpp_action::ServerGoalHandle<NamedAction>;
  using Motion = my_robot_commander::MotionController;
  using Scene = my_robot_commander::PickPlaceScene;
  using Candidate = my_robot_interface::msg::GraspCandidate;

public:
  explicit PickPlaceExecutor(const rclcpp::Node::SharedPtr & node)
  : node_(node), tf_buffer_(node->get_clock()), tf_listener_(tf_buffer_)
  {
    Motion::Options options;
    options.arm_group = parameter(node_, "arm_group", options.arm_group);
    options.gripper_group = parameter(node_, "gripper_group", options.gripper_group);
    frame_ = options.reference_frame = parameter(node_, "reference_frame", options.reference_frame);
    tool_frame_ = options.end_effector_link = parameter<std::string>(node_, "end_effector_link", "link6");
    options.velocity_scaling = parameter(node_, "velocity_scaling", options.velocity_scaling);
    options.acceleration_scaling = parameter(node_, "acceleration_scaling", options.acceleration_scaling);
    options.planning_time = parameter(node_, "planning_time", options.planning_time);
    options.cartesian_step = parameter(node_, "cartesian_step", options.cartesian_step);
    options.ik_timeout = parameter(node_, "ik_timeout", options.ik_timeout);
    tool_to_tcp_ = vector3(parameter<std::vector<double>>(node_, "tool_to_tcp", {0, 0, 0.132}));
    offset_ = vector3(parameter<std::vector<double>>(node_, "grasp_offset", {0, 0, 0}));
    const auto rpy = vector3(parameter<std::vector<double>>(
        node_, "grasp_rpy", {0, 3.141592653589793, 0}));
    tool_rotation_.setRPY(rpy.x(), rpy.y(), rpy.z());
    approach_ = parameter(node_, "approach_distance", 0.04);
    // 候选表面种子点 → 夹持中心的内移量：GraspNet 参考点落在物体表面，
    // 而 Piper 指尖仅超出夹持中心 3.8 mm，直接当夹持中心会停在表面上抓空。
    candidate_depth_fraction_ = parameter(node_, "candidate_depth_fraction", 0.6);
    candidate_depth_offset_ = parameter(node_, "candidate_depth_offset", 0.005);
    // 抓取坐标系（+x 开合轴）→ 工具坐标系（+y 开合轴，Piper 手指沿 link6 ±Y 滑动）的绕自身 z 轴旋转。
    const double candidate_roll_deg = parameter(node_, "candidate_roll_deg", -90.0);
    candidate_roll_.setRPY(0.0, 0.0, candidate_roll_deg * M_PI / 180.0);
    // 候选开口的粗筛倍数：模型 width 系统性偏大（对 30 mm 方块输出 78–88 mm），
    // 按同一阈值卡会拒掉全部候选，所以只拦远超出夹爪能力的值。
    candidate_width_limit_ = parameter(node_, "candidate_width_limit", 1.5);
    // 姿态准入：2026-11-18 实测 41° 候选能过准入但放置 IK 失败，34° 倾斜即使
    // 位置精确也抓不住贴地方块；收到 25°，在“能抓住”与“候选可用率”间取平衡。
    candidate_max_tilt_deg_ = parameter(node_, "candidate_max_tilt_deg", 25.0);
    // 偏心准入：候选索引点与物体观测中心的水平距离。当前候选实测落 11–21 mm，
    // 阈值取 20 mm 才能观察到斜抓效果；该值尚未按抓取成功率标定。
    candidate_max_offset_ = parameter(node_, "candidate_max_offset", 0.02);
    candidate_height_margin_ = parameter(node_, "candidate_height_margin", 0.008);
    // 隔离实验开关：只取候选姿态，位置改用观测中心。
    // 用于区分“抓不中是因为参考点偏心”还是“倾斜姿态本身抓不住”，非正式配置。
    candidate_centre_snap_ = parameter(node_, "candidate_centre_snap", false);
    geometry_grasp_ranking_ = parameter(node_, "geometry_grasp_ranking", true);
    // 宽度保守估计开关：视觉不输出物体朝向（depth_localizer 恒发单位四元数），
    // 按名义姿态投影会低估斜放物体的真实宽度，导致释放开口不足、夹爪刮带物体。
    width_worst_case_ = parameter(node_, "grasp_width_worst_case", true);
    lift_ = parameter(node_, "lift_distance", 0.06);
    transport_z_ = parameter(node_, "transport_height", 0.08);
    clearance_ = parameter(node_, "release_clearance", 0.002);
    retreat_ = parameter(node_, "retreat_distance", 0.04);
    open_width_ = parameter(node_, "gripper_open_width", 0.07);
    grasp_width_ = parameter(node_, "gripper_grasp_width", 0.024);
    release_margin_ = parameter(node_, "gripper_release_margin", 0.006);
    compression_ = parameter(node_, "gripper_compression", 0.002);
    signs_ = parameter<std::vector<double>>(node_, "gripper_joint_signs", {1.0, -1.0});
    max_age_ = parameter(node_, "max_target_age", 5.0);
    tf_timeout_ = parameter(node_, "tf_timeout", 0.3);
    if (signs_.size() != 2 || open_width_ <= 0 || compression_ < 0 ||
      !std::isfinite(grasp_width_) || grasp_width_ <= 0 || grasp_width_ >= open_width_ ||
      !std::isfinite(release_margin_) || release_margin_ <= 0 ||
      approach_ <= 0 || lift_ <= 0 || retreat_ <= 0 || clearance_ < 0)
    {
      throw std::invalid_argument("Invalid gripper configuration or approach/lift/retreat distances");
    }
    if (!(candidate_depth_fraction_ > 0.0 && candidate_depth_fraction_ < 1.0)) {
      throw std::invalid_argument("candidate_depth_fraction must be between zero and one");
    }
    if (!std::isfinite(candidate_depth_offset_) || candidate_depth_offset_ < 0) {
      throw std::invalid_argument("candidate_depth_offset must be non-negative");
    }
    if (!std::isfinite(candidate_width_limit_) || candidate_width_limit_ <= 1.0) {
      throw std::invalid_argument("candidate_width_limit must exceed 1");
    }
    if (!std::isfinite(candidate_max_tilt_deg_) || candidate_max_tilt_deg_ <= 0.0 ||
      candidate_max_tilt_deg_ >= 90.0)
    {
      throw std::invalid_argument("candidate_max_tilt_deg must be within (0, 90)");
    }
    if (!std::isfinite(candidate_max_offset_) || candidate_max_offset_ < 0.0) {
      throw std::invalid_argument("candidate_max_offset must be non-negative");
    }
    if (!std::isfinite(candidate_height_margin_) || candidate_height_margin_ < 0.0) {
      throw std::invalid_argument("candidate_height_margin must be non-negative");
    }
    motion_ = std::make_unique<Motion>(node_, options);
    scene_ = std::make_unique<Scene>(node_, tf_buffer_, frame_, options.end_effector_link);
    objects_sub_ = node_->create_subscription<my_robot_interface::msg::DetectedObjectArray>(
      parameter<std::string>(node_, "objects_topic", "/perception/objects"), 10,
      [this](my_robot_interface::msg::DetectedObjectArray::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(observations_mutex_);
        observations_ = msg;
        if (observation_history_.empty() ||
          rclcpp::Time(msg->header.stamp) > rclcpp::Time(observation_history_.back()->header.stamp))
        {
          observation_history_.push_back(msg);
          if (observation_history_.size() > 8) {observation_history_.erase(observation_history_.begin());}
        }
      });

    const auto debug_qos = rclcpp::QoS(1).transient_local();
    selected_reference_pub_ = node_->create_publisher<geometry_msgs::msg::PoseArray>(
      "grasp/selected_reference", debug_qos);
    target_tcp_pub_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>(
      "grasp/selected_tcp", debug_qos);
    measured_tcp_pub_ = node_->create_publisher<geometry_msgs::msg::PoseArray>(
      "grasp/measured_tcp", debug_qos);

    const auto name = parameter<std::string>(node_, "action_name", "/manipulation/pick_place");
    server_ = rclcpp_action::create_server<Action>(node_, name,
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const Action::Goal> goal) {
        // 共享状态只在持有 busy_ 后读写；重排后拒绝分支必须归还，否则永久锁死。
        if (busy_.exchange(true)) {
          RCLCPP_WARN(node_->get_logger(), "Rejected busy goal");
          return rclcpp_action::GoalResponse::REJECT;
        }
        if (!validGoal(*goal) || holding_ || scene_->holding()) {
          busy_ = false;
          RCLCPP_WARN(node_->get_logger(), "Rejected invalid goal or object still held");
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](const std::shared_ptr<GoalHandle>) {
        // 当前运动调用为同步执行：接受取消，在当前动作结束后停止后续动作。
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> handle) {
        if (worker_.joinable()) {
          worker_.join();
        }
        worker_ = std::thread([this, handle]() { execute(handle); });
      });
    RCLCPP_INFO(node_->get_logger(), "PickPlace executor ready: %s", name.c_str());
    named_server_ = rclcpp_action::create_server<NamedAction>(node_,
      parameter<std::string>(node_, "move_to_named_action", "/manipulation/move_to_named"),
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const NamedAction::Goal> goal) {
        if (busy_.exchange(true)) {
          return rclcpp_action::GoalResponse::REJECT;
        }
        // 与抓放同一规则：带载时不能拿命名运动移开手臂，必须先走显式恢复。
        // 拒绝分支必须归还 busy_，否则后续请求永久锁死。
        const bool loaded = holding_ || scene_->holding();
        if (goal->target.empty() || loaded) {
          busy_ = false;
          RCLCPP_WARN(node_->get_logger(), "Rejected named target %s: %s", goal->target.c_str(),
            loaded ? "object still held" : "empty target");
          return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [](std::shared_ptr<NamedHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
      [this](std::shared_ptr<NamedHandle> handle) {
        if (worker_.joinable()) { worker_.join(); }
        worker_ = std::thread([this, handle]() { executeNamed(handle); });
      });

    // If an action stops with a carried object, release it explicitly after recovery.
    recovery_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    release_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "/manipulation/release_held_object",
      [this](std::shared_ptr<std_srvs::srv::Trigger::Request>,
      std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        if (busy_.exchange(true)) {
          response->message = "Executor is busy";
          return;
        }
        try {
          const bool loaded = holding_ || scene_->holding();
          double width = open_width_;
          bool scene_only = false;
          // 带载时先沿已配置的目标卸载；不在失败点直接松爪。
          if (loaded) {
            if (!recovery_) {
              throw std::runtime_error(
                "Load present without a recovery target; move the arm manually before releasing");
            }
            const auto target = *recovery_;
            scene_only = target.scene_only;
            // scene_only 表示夹爪已张开、只剩 MoveIt 附着；重走放置路径会去卸载早已落定的物块。
            if (!scene_only) {
              if (!scene_->holding()) {
                scene_->attach();  // Do not move a possible load without its collision model.
              }
              const auto transform = tf_buffer_.lookupTransform(frame_, tool_frame_, tf2::TimePointZero);
              tf2::Transform tool;
              tf2::fromMsg(transform.transform, tool);
              auto lifted = tool * tool_to_tcp_;
              lifted.setZ(std::max(lifted.z(), target.above.z()));
              // 恢复路径沿用抓取时的姿态：物体仍被夹住，不能相对夹爪转动。
              if (!motion_->moveToPose(toolPose(lifted, target.rotation, tool_to_tcp_, frame_), true) ||
                !motion_->moveToPose(toolPose(target.above, target.rotation, tool_to_tcp_, frame_)) ||
                !motion_->moveToPose(toolPose(target.tcp, target.rotation, tool_to_tcp_, frame_), true))
              {
                throw std::runtime_error("Cannot reach recovery placement; load retained");
              }
              width = target.release_width;
            }
          }
          if (!scene_only && !motion_->moveGripperToJoints(gripperJoints(width))) {
            throw std::runtime_error("Opening gripper failed");
          }
          if (loaded && !scene_only) {
            // 张爪命令已完成；场景更新失败时重试只处理附着状态。
            holding_ = false;
            recovery_->scene_only = true;
          }
          if (scene_->holding()) {
            try {
              scene_->release();
            } catch (const std::exception & error) {
              throw std::runtime_error(
                (scene_only ? "Stale MoveIt attachment could not be released: "
                 : "Gripper opened but MoveIt attachment release failed: ") + std::string(error.what()));
            }
          }
          holding_ = false;
          scene_->restoreTouch();
          recovery_.reset();
          response->success = true;
          response->message = scene_only ?
            "Gripper was already open; stale MoveIt attachment cleared without moving the arm" :
            "Recovery placement/opening completed; verify using fresh observations";
        } catch (const std::exception & error) {
          response->message = error.what();
        }
        busy_ = false;
      }, rmw_qos_profile_services_default, recovery_group_);
  }

  ~PickPlaceExecutor()
  {
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  std::vector<double> gripperJoints(double width) const
  {
    std::vector<double> joints;
    for (const auto sign : signs_) {joints.push_back(sign * width / 2.0);}
    return joints;
  }

  // Cache perception callbacks; apply a consistent snapshot before each motion.
  void syncScene()
  {
    my_robot_interface::msg::DetectedObjectArray::ConstSharedPtr observations;
    {
      std::lock_guard<std::mutex> lock(observations_mutex_);
      observations = observations_;
    }
    scene_->sync(observations);
  }

  void executeNamed(const std::shared_ptr<NamedHandle> & handle)
  {
    auto result = std::make_shared<NamedAction::Result>();
    try {
      syncScene();
      if (!handle->is_canceling()) {
        result->success = motion_->moveToNamedTarget(handle->get_goal()->target);
      }
      result->message = result->success ? "Named target reached" : "Named motion failed";
    } catch (const std::exception & error) {
      result->message = error.what();
    }
    busy_ = false;
    if (rclcpp::ok()) {
      if (handle->is_canceling()) {
        result->success = false;
        result->message = "Canceled after current named motion";
        handle->canceled(result);
      } else if (result->success) {
        handle->succeed(result);
      } else {
        handle->abort(result);
      }
    }
  }

  bool validGoal(const Action::Goal & goal) const
  {
    const auto pose_valid = [](const geometry_msgs::msg::PoseStamped & p) {
      const auto & v = p.pose.position;
      const auto & q = p.pose.orientation;
      return !p.header.frame_id.empty() && std::isfinite(v.x) && std::isfinite(v.y) &&
             std::isfinite(v.z) && std::isfinite(q.x) && std::isfinite(q.y) &&
             std::isfinite(q.z) && std::isfinite(q.w) &&
             std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w)) > 1e-9;
    };
    const auto & d = goal.object_dimensions;
    return !goal.object_id.empty() && pose_valid(goal.object_pose) && pose_valid(goal.place_pose) &&
           std::isfinite(d.x) && d.x > 0 && std::isfinite(d.y) && d.y > 0 &&
           std::isfinite(d.z) && d.z > 0;
  }

  geometry_msgs::msg::PoseStamped inBase(const geometry_msgs::msg::PoseStamped & pose)
  {
    auto result = pose.header.frame_id == frame_ ? pose :
      tf_buffer_.transform(pose, frame_, tf2::durationFromSec(tf_timeout_));
    tf2::Quaternion q;
    tf2::fromMsg(result.pose.orientation, q);
    const auto & p = result.pose.position;
    if (!std::isfinite(q.length2()) || q.length2() < 1e-18 ||
      !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
    {
      throw std::runtime_error("invalid pose geometry");
    }
    q.normalize();
    result.pose.orientation = tf2::toMsg(q);
    return result;
  }

  // 本次抓取的完整目标：姿态、夹持中心与闭合开口。
  // 候选存在时整条透传；候选缺失或本身不合法时退回固定向下，并在日志里留因。
  static constexpr double kAdaptiveGripperClearance = 0.004;  // m, not scaled by object size

  struct GraspTarget
  {
    tf2::Quaternion rotation;
    tf2::Vector3 point;
    double closed_width = 0.0;
    std::string source;
    std::optional<geometry_msgs::msg::PoseStamped> reference;
    size_t batch_rank = 0;
    bool adaptive_depth = false;
  };

  struct CandidateDepth
  {
    enum class Source { MODEL_CHORD, TOP_FACE_FRACTION, TOP_FACE_CONFIGURED };
    double axial;
    Source source;

    const char * name() const
    {
      switch (source) {
        case Source::TOP_FACE_FRACTION: return "trusted_chord";
        case Source::TOP_FACE_CONFIGURED: return "trusted_configured";
        default: return "chord";
      }
    }
  };

  // 单个候选 → 可执行目标。不合格返回 nullopt 并写出原因；合格之前已做完滚转 IK 搜索。
  std::optional<GraspTarget> candidateTarget(const Candidate & candidate,
    const geometry_msgs::msg::PoseStamped & object, const tf2::Vector3 & displacement,
    const geometry_msgs::msg::Vector3 & dimensions,
    const moveit_msgs::msg::PlanningScene & placement_scene,
    double height_limit, bool face_yaw_valid, std::string * reason,
    std::optional<CandidateDepth> depth = {},
    const moveit_msgs::msg::PlanningScene * grasp_scene = nullptr)
  {
    GraspTarget target;
    target.closed_width = std::max(0.0, grasp_width_ - compression_);
    target.source = "graspnet";
    try {
      if (!std::isfinite(candidate.width) || candidate.width <= 0.0) {
        throw std::runtime_error("candidate opening is not finite or positive");
      }
      // width 是模型的回归值（解码时已含安全放大），与真实开口的关系未标定，
      // 因此不做硬拒绝，只排除对任何夹爪都无意义的粗大值。
      if (candidate.width > open_width_ * candidate_width_limit_) {
        throw std::runtime_error("candidate opening far exceeds gripper capability");
      }
      const auto & pose = candidate.tcp_pose.pose;
      tf2::Quaternion grasp_frame;
      tf2::fromMsg(pose.orientation, grasp_frame);
      auto approach = tf2::quatRotate(grasp_frame, tf2::Vector3(0, 0, 1));
      // 接近轴偏离竖直的夹角：放置路径只在接近竖直时几何一致。
      const double tilt = std::acos(std::clamp(-approach.z(), -1.0, 1.0)) * 180.0 / M_PI;
      if (tilt > candidate_max_tilt_deg_) {
        throw std::runtime_error("candidate tilt " + std::to_string(tilt) + " deg exceeds limit");
      }
      const tf2::Vector3 point(pose.position.x, pose.position.y, pose.position.z);
      const double offset = std::hypot(point.x() - object.pose.position.x,
        point.y() - object.pose.position.y);
      if (offset > candidate_max_offset_) {
        throw std::runtime_error("candidate lies " + std::to_string(offset) + " m from object centre");
      }
      // 保留原模型参考点的高度筛选；可信顶面入深在选定竖直姿态后另算。
      const tf2::Vector3 center(object.pose.position.x, object.pose.position.y, object.pose.position.z);
      const double axial = depth && depth->source == CandidateDepth::Source::MODEL_CHORD ?
        depth->axial : candidate_depth_offset_;
      auto chosen = candidate_centre_snap_ ? center + offset_ : point + approach * axial;
      const double height_offset = std::abs(chosen.z() - center.z());
      if (height_offset > height_limit) {
        *reason = "TCP vertical offset " + std::to_string(height_offset * 1000.0) +
          " mm exceeds object envelope " + std::to_string(height_limit * 1000.0) + " mm";
        RCLCPP_WARN(node_->get_logger(), "Rejecting candidate for %s: %s",
          candidate.object_id.c_str(), reason->c_str());
        return std::nullopt;
      }
      auto tool = (grasp_frame * candidate_roll_).normalized();
      const bool face_refined = face_yaw_valid && !candidate_centre_snap_;
      double transverse_shift = 0.0;
      if (face_refined) {
        // 对可信直立方块，模型开合轴选择一对侧面，不用模型上缘/侧棱的点作夹持点。
        tf2::Quaternion object_rotation;
        tf2::fromMsg(object.pose.orientation, object_rotation);
        const auto opening = tf2::quatRotate(tool, tf2::Vector3(0, 1, 0));
        const auto axis = tf2::quatRotate(object_rotation.inverse(), opening);
        const auto face = tf2::quatRotate(object_rotation,
          std::abs(axis.x()) >= std::abs(axis.y()) ? tf2::Vector3(1, 0, 0) : tf2::Vector3(0, 1, 0));
        tool.setRPY(0, M_PI, std::atan2(face.y(), face.x()) - M_PI / 2.0);
        approach.setValue(0, 0, -1);
        if (depth) {
          const auto z = my_robot_commander::graspHeightFromTop(dimensions.z, depth->axial);
          if (!z) {
            *reason = "trusted-face insertion outside object height";
            return std::nullopt;
          }
          chosen = center + tf2::Vector3(0, 0, *z);
        } else {
          chosen = center + offset_;  // 无可靠顶面几何时保留原中心偏移。
        }
      } else if (!candidate_centre_snap_) {
        const auto opening = tf2::quatRotate(tool, tf2::Vector3(0, 1, 0));
        // 没有可信侧面时，只消除指面横向偏心；不沿开合轴或世界 Z 移动。
        // 只在半个最小水平尺寸内修正，过远的候选不强行拉到中心。
        const double max_shift = std::min(candidate_max_offset_, 0.5 * std::min(dimensions.x, dimensions.y));
        const auto aligned = my_robot_commander::alignGraspTransverseXY(chosen, center, opening, max_shift);
        if (!aligned) {
          *reason = "no transverse alignment within object size bound";
          return std::nullopt;
        }
        transverse_shift = (*aligned - chosen).length();
        chosen = *aligned;
      }
      // 平行夹爪反向等效；90° 会改变接触方向，应作为不同的模型候选。
      for (const double degrees : {0.0, 180.0}) {
        tf2::Quaternion spin;
        spin.setRPY(0.0, 0.0, degrees * M_PI / 180.0);
        const auto rotation = (tool * spin).normalized();
        // 候选除了放置侧可解，还需在抓取侧有预抓与抓取的 IK 解。
        // 这只是粗筛；路径碰撞与实际运动仍由后续规划和执行处理。
        const auto pre_pick = chosen - approach * approach_;
        if (!motion_->canReachPose(toolPose(pre_pick, rotation, tool_to_tcp_, frame_)) ||
          !motion_->canReachPose(toolPose(chosen, rotation, tool_to_tcp_, frame_)))
        {
          *reason = "no grasp-side IK solution for roll variant";
          continue;
        }
        if (!placementReachable(rotation, chosen, chosen + displacement)) {
          *reason = "no placement-side IK solution for roll variant";
          continue;
        }
        const double closed_width = std::min(target.closed_width, candidate.width);
        double width = graspWidth(object.pose, dimensions, rotation);
        if (width_worst_case_) {
          const auto opening = tf2::quatRotate(rotation, tf2::Vector3(0, 1, 0));
          width = std::max(width, worstCaseWidth(dimensions, opening));
        }
        if (width >= open_width_) {
          *reason = "object is wider than configured gripper opening";
          continue;
        }
        const double release_width = std::min(open_width_, std::max(width, grasp_width_) + release_margin_);
        const auto closed = gripperJoints(closed_width);
        const double gap = depth ? kAdaptiveGripperClearance : 0.0;
        if (depth) {
          const auto open = gripperJoints(open_width_);
          if (!grasp_scene ||
            motion_->canReleaseAt(toolPose(pre_pick, rotation, tool_to_tcp_, frame_), open, open,
              *grasp_scene, gap) != Motion::ReleaseCheck::OK ||
            motion_->canReleaseAt(toolPose(chosen, rotation, tool_to_tcp_, frame_), closed, open,
              *grasp_scene, gap) != Motion::ReleaseCheck::OK)
          {
            *reason = "adaptive grasp-side geometry/clearance or IK check failed";
            continue;
          }
        }
        const auto release = motion_->canReleaseAt(
          toolPose(chosen + displacement, rotation, tool_to_tcp_, frame_),
          closed, gripperJoints(release_width), placement_scene, gap);
        if (release != Motion::ReleaseCheck::OK) {
          *reason = release == Motion::ReleaseCheck::BLOCKED ?
            "placement release space blocked" : "placement release IK unavailable";
          continue;
        }
        target.rotation = rotation;
        target.point = chosen;
        // 候选只能要求更小开口：标称闭合宽度仍是上限，不把预测宽度当作真实物体宽度。
        target.closed_width = closed_width;
        target.adaptive_depth = depth.has_value();
        const bool centered = face_refined || candidate_centre_snap_;
        RCLCPP_INFO(node_->get_logger(),
          "Using grasp candidate: tcp (%.4f, %.4f, %.4f) approach (%.3f, %.3f, %.3f) "
          "roll %.0f deg closed %.4f m reference-to-TCP %.2f mm square side refinement=%s "
          "transverse correction=%.2f mm depth_source=%s fraction=%.2f axial_mm=%.2f",
          target.point.x(), target.point.y(), target.point.z(),
          approach.x(), approach.y(), approach.z(), degrees, target.closed_width,
          (chosen - point).length() * 1000.0, face_refined ? "yes" : "no", 1000.0 * transverse_shift,
          depth ? depth->name() : (centered ? "center" : "configured"),
          depth && depth->source != CandidateDepth::Source::TOP_FACE_CONFIGURED ?
          candidate_depth_fraction_ : 0.0, 1000.0 * (depth ? depth->axial : (centered ? 0.0 : axial)));
        return target;
      }
      return std::nullopt;
    } catch (const std::exception & error) {
      *reason = error.what();
      return std::nullopt;
    }
  }

  GraspTarget resolveGrasp(const Action::Goal & goal, const geometry_msgs::msg::PoseStamped & object,
    const tf2::Vector3 & displacement, const moveit_msgs::msg::PlanningScene & placement_scene)
  {
    GraspTarget target;
    target.rotation = tool_rotation_;
    target.closed_width = std::max(0.0, grasp_width_ - compression_);
    target.source = "traditional";
    target.point = tf2::Vector3(object.pose.position.x, object.pose.position.y,
      object.pose.position.z) + offset_;
    struct RankedCandidate {Candidate candidate; size_t index; double cost;};
    std::vector<RankedCandidate> ranked;
    std::string reason = "no reachable roll variant";
    int rejected = 0;
    tf2::Quaternion object_rotation;
    tf2::fromMsg(object.pose.orientation, object_rotation);
    for (size_t i = 0; i < goal.grasp_candidates.size(); ++i) {
      auto candidate = goal.grasp_candidates[i];
      try {
        // 候选与目标必须属于同一物体；空 ID 沿用历史客户端的兼容行为。
        if (!candidate.object_id.empty() && candidate.object_id != goal.object_id) {
          throw std::runtime_error("candidate object_id does not match the target");
        }
        candidate.tcp_pose = inBase(candidate.tcp_pose);
        const auto & p = candidate.tcp_pose.pose.position;
        tf2::Quaternion grasp;
        tf2::fromMsg(candidate.tcp_pose.pose.orientation, grasp);
        const auto approach = tf2::quatRotate(grasp, tf2::Vector3(0, 0, 1));
        const auto error = tf2::Vector3(p.x, p.y, p.z) + approach * candidate_depth_offset_ - target.point;
        const double radius = 0.5 * std::min(goal.object_dimensions.x, goal.object_dimensions.y);
        // 一个半边长的偏心与约 22.5° 的开合轴偏差具有相同代价。
        const double cost = goal.face_yaw_valid ?
          sideError(object_rotation, grasp * candidate_roll_) / (M_PI / 4.0) +
          (candidate_centre_snap_ ? 0.0 : 0.5 * std::hypot(error.x(), error.y()) / radius) : 0.0;
        if (!std::isfinite(cost)) {throw std::runtime_error("invalid grasp geometry");}
        ranked.push_back({std::move(candidate), i, cost});
      } catch (const std::exception & error) {
        reason = error.what();
        RCLCPP_INFO(node_->get_logger(), "Grasp %s rejected batch rank=%zu: %s",
          goal.object_id.c_str(), i + 1, reason.c_str());
        ++rejected;
      }
    }
    if (goal.face_yaw_valid && geometry_grasp_ranking_) {
      std::stable_sort(ranked.begin(), ranked.end(),
        [](const auto & a, const auto & b) {return a.cost < b.cost;});
    }
    const auto & d = goal.object_dimensions;
    // 已知为直立方块时用标称高度。姿态未知时用外接球的半径作为保守高度上限。
    const double height_limit = 0.5 * (goal.face_yaw_valid ? d.z : std::hypot(d.x, d.y, d.z)) +
      candidate_height_margin_;
    const auto & world = placement_scene.world.collision_objects;
    const auto shape = std::find_if(world.begin(), world.end(),
      [&](const auto & o) {return o.id == goal.object_id;});
    using Primitive = shape_msgs::msg::SolidPrimitive;
    const bool depth_geometry_ready = !ranked.empty() && !candidate_centre_snap_ &&
      !placement_scene.is_diff && !placement_scene.robot_state.is_diff &&
      shape != world.end() && shape->primitives.size() == 1 &&
      std::any_of(world.begin(), world.end(), [](const auto & o) {
        return o.id.rfind("environment/", 0) == 0;
      }) && tf2::quatRotate(object_rotation, tf2::Vector3(0, 0, 1)).z() > 0.99999 &&
      std::isfinite(d.x) && std::isfinite(d.y);
    const bool is_box = depth_geometry_ready && shape->primitives.front().type == Primitive::BOX;
    const bool trusted_face = goal.face_yaw_valid && is_box && std::isfinite(d.z) && d.z > 0;
    const bool use_chord = depth_geometry_ready && !goal.face_yaw_valid &&
      (is_box || shape->primitives.front().type == Primitive::CYLINDER);
    moveit_msgs::msg::PlanningScene grasp_scene;
    if (use_chord || trusted_face) {grasp_scene = scene_->placementScene(placement_scene, object);}
    using Source = CandidateDepth::Source;
    for (const auto & item : ranked) {
      std::optional<GraspTarget> accepted;
      if (trusted_face) {
        // 竖直居中时，沿接近轴的有效线段就是物体高度。两种深度均检查 4 mm 净空。
        for (const auto & depth : {CandidateDepth{candidate_depth_fraction_ * d.z, Source::TOP_FACE_FRACTION},
            CandidateDepth{candidate_depth_offset_, Source::TOP_FACE_CONFIGURED}})
        {
          accepted = candidateTarget(item.candidate, object, displacement, d, placement_scene,
            height_limit, goal.face_yaw_valid, &reason, depth, &grasp_scene);
          if (accepted) {break;}
          RCLCPP_INFO(node_->get_logger(), "Grasp %s rank=%zu %s %.2f mm rejected: %s",
            goal.object_id.c_str(), item.index + 1, depth.name(), 1000.0 * depth.axial, reason.c_str());
        }
      } else if (use_chord) {
        const auto & p = item.candidate.tcp_pose.pose;
        const auto & c = object.pose.position;
        tf2::Quaternion q;
        tf2::fromMsg(p.orientation, q);
        const auto axis = tf2::quatRotate(q, tf2::Vector3(0, 0, 1));
        const auto depth = my_robot_commander::graspDepthAlongChord(
          {p.position.x - c.x, p.position.y - c.y, p.position.z - c.z},
          {axis.x(), axis.y(), axis.z()}, 0.5 * std::min(d.x, d.y), 0.5 * d.z,
          candidate_depth_fraction_);
        if (depth) {
          accepted = candidateTarget(item.candidate, object, displacement, d, placement_scene,
            height_limit, goal.face_yaw_valid, &reason,
            CandidateDepth{*depth, Source::MODEL_CHORD}, &grasp_scene);
        } else {
          reason = "no forward chord with a near-surface seed";
        }
        if (!accepted) {
          RCLCPP_INFO(node_->get_logger(), "Grasp %s rank=%zu adaptive depth fallback: %s",
            goal.object_id.c_str(), item.index + 1, reason.c_str());
        }
      }
      if (!accepted && !trusted_face) {
        accepted = candidateTarget(item.candidate, object, displacement, d,
          placement_scene, height_limit, goal.face_yaw_valid, &reason);
      }
      if (accepted) {
        accepted->reference = item.candidate.tcp_pose;
        accepted->batch_rank = item.index + 1;
        const auto approach = tf2::quatRotate(accepted->rotation, tf2::Vector3(0, 0, 1));
        const auto opening = tf2::quatRotate(accepted->rotation, tf2::Vector3(0, 1, 0));
        const auto tilt = std::acos(std::clamp(-approach.z(), -1.0, 1.0));
        RCLCPP_INFO(node_->get_logger(),
          "Grasp %s: batch rank=%zu approach tilt=%.2f deg, opening axis=(%.5f, %.5f, %.5f)",
          goal.object_id.c_str(), item.index + 1, tilt * 180.0 / M_PI,
          opening.x(), opening.y(), opening.z());
        if (goal.face_yaw_valid) {
          RCLCPP_INFO(node_->get_logger(), "Grasp %s: opening-to-face=%.2f deg, visual geometry ranking=%s",
            goal.object_id.c_str(), sideError(object_rotation, accepted->rotation) * 180.0 / M_PI,
            geometry_grasp_ranking_ ? "on" : "off");
        }
        return *accepted;
      }
      RCLCPP_INFO(node_->get_logger(), "Grasp %s rejected batch rank=%zu: %s",
        goal.object_id.c_str(), item.index + 1, reason.c_str());
      ++rejected;
    }
    if (rejected > 0) {
      RCLCPP_WARN(node_->get_logger(), "Ignoring %d grasp candidate(s): %s",
        rejected, reason.c_str());
    }
    return target;
  }

  // 放置侧的 IK 粗查：与 execute() 里的 pre_place / put 计算保持一致。
  // 实测同一接近轴（20°）同一位置，roll 0° 返回 NO_IK_SOLUTION 而 90/180/270 均可解——
  // 候选不可达的主因是滚转而非倾斜。预筛必须同时覆盖搬运平面与放置位本身：
  // 只查 pre_place 时选中的 41° 候选仍会在完整预检里失败，浪费整次抓取。
  bool placementReachable(const tf2::Quaternion & rotation, const tf2::Vector3 & pick,
    const tf2::Vector3 & put)
  {
    const auto approach = tf2::quatRotate(rotation, tf2::Vector3(0, 0, 1));
    const auto cleared = pick - approach * lift_;
    const auto pre_put = put - approach * retreat_;
    const tf2::Vector3 pre_place(pre_put.x(), pre_put.y(),
      std::max({transport_z_, cleared.z(), pre_put.z()}));
    if (!motion_->canReachPose(toolPose(pre_place, rotation, tool_to_tcp_, frame_))) {return false;}
    return motion_->canReachPose(toolPose(put, rotation, tool_to_tcp_, frame_));
  }

  bool interrupted(const std::shared_ptr<GoalHandle> & handle) const
  {
    return !rclcpp::ok() || handle->is_canceling();
  }

  void publishGraspTarget(const GoalHandle & handle, const GraspTarget & grasp)
  {
    const auto action_id = rclcpp_action::to_string(handle.get_goal_id());
    const auto & id = handle.get_goal()->object_id;
    auto selected = toolPose(grasp.point, (grasp.rotation * tool_to_display).normalized(),
      tf2::Vector3(0, 0, 0), frame_);
    selected.header.stamp = node_->now();
    geometry_msgs::msg::PoseArray reference;
    reference.header = selected.header;
    if (grasp.reference) {
      reference.poses.push_back(grasp.reference->pose);
      const auto & stamp = grasp.reference->header.stamp;
      const auto & point = grasp.reference->pose.position;
      RCLCPP_INFO(node_->get_logger(),
        "Pick action %s reference for %s: batch rank=%zu observation=%d.%09u reference=(%.4f, %.4f, %.4f) in %s",
        action_id.c_str(), id.c_str(), grasp.batch_rank, stamp.sec, stamp.nanosec,
        point.x, point.y, point.z, frame_.c_str());
    }
    geometry_msgs::msg::PoseArray pending;
    pending.header = selected.header;
    measured_tcp_pub_->publish(pending);
    selected_reference_pub_->publish(reference);
    target_tcp_pub_->publish(selected);
  }

  void publishGraspMeasurement(const GoalHandle & handle, const GraspTarget & grasp)
  {
    const auto action_id = rclcpp_action::to_string(handle.get_goal_id());
    const auto & id = handle.get_goal()->object_id;
    const auto & target = grasp.point;
    const auto & rotation = grasp.rotation;
    try {
      const auto transform = tf_buffer_.lookupTransform(frame_, tool_frame_, tf2::TimePointZero);
      tf2::Transform measured_tool;
      tf2::fromMsg(transform.transform, measured_tool);
      const auto measured = measured_tool * tool_to_tcp_;
      const auto measured_rotation = measured_tool.getRotation().normalized();
      auto actual = toolPose(measured, (measured_rotation * tool_to_display).normalized(),
        tf2::Vector3(0, 0, 0), frame_);
      actual.header.stamp = transform.header.stamp;
      geometry_msgs::msg::PoseArray snapshot;
      snapshot.header = actual.header;
      snapshot.poses.push_back(actual.pose);
      measured_tcp_pub_->publish(snapshot);
      const auto error = tf2::quatRotate((rotation * tool_to_display).inverse(), measured - target) * 1000.0;
      RCLCPP_INFO(node_->get_logger(),
        "Pre-close TCP %s tracking error: %.2f mm, %.2f deg (opening %+.2f, transverse %+.2f, approach %+.2f mm) action=%s source=%s",
        id.c_str(), error.length(), rotation.angleShortestPath(measured_rotation) * 180.0 / M_PI,
        error.x(), error.y(), error.z(), action_id.c_str(), grasp.source.c_str());
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN(node_->get_logger(), "Cannot measure pre-close TCP: %s", error.what());
    }
  }

  void execute(const std::shared_ptr<GoalHandle> & handle)
  {
    auto result = std::make_shared<Action::Result>();
    bool gripper_open = false;
    recovery_.reset();
    // 记录失败发生在哪个预检阶段，随结果返回；运动阶段的失败保持 NONE。
    uint8_t precheck = Action::Result::PRECHECK_NONE;
    auto feedback = std::make_shared<Action::Feedback>();
    const auto stage = [&](uint8_t value, const std::string & message) {
      feedback->stage = value;
      feedback->message = message;
      if (rclcpp::ok()) {
        handle->publish_feedback(feedback);
      }
    };
    const auto step = [&](const std::string & name, const std::function<bool()> & operation) {
      if (interrupted(handle)) {
        throw std::runtime_error("Canceled before " + name);
      }
      if (!operation()) {
        throw std::runtime_error(name + " failed");
      }
    };
    // 只有确定未下发才改用自由规划；执行未确认时机械臂可能已离开原姿态，重发会掩盖失败。
    const auto moveResult = [&](const tf2::Vector3 & tcp, const tf2::Quaternion & rotation,
        bool cartesian) {
        return motion_->moveToPoseResult(toolPose(tcp, rotation, tool_to_tcp_, frame_), cartesian);
      };
    const auto move = [&](const tf2::Vector3 & tcp, const tf2::Quaternion & rotation, bool cartesian) {
      using Followup = my_robot_commander::MotionFollowup;
      const auto result = moveResult(tcp, rotation, cartesian);
      switch (my_robot_commander::motionFollowup(result, cartesian, interrupted(handle))) {
        case Followup::DONE: return true;
        case Followup::FAILED: return false;
        case Followup::UNCONFIRMED:
          throw std::runtime_error("Motion execution unconfirmed; arm state unknown and not retried");
        case Followup::RETRY_FREE_PLANNING: break;
      }
      // 斜姿态下直线插值容易中途碰撞；退到自由规划重试一次，并留下归因。
      RCLCPP_WARN(node_->get_logger(), "Cartesian motion was not dispatched; retrying with free planning");
      switch (my_robot_commander::motionFollowup(
          moveResult(tcp, rotation, false), false, interrupted(handle)))
      {
        case Followup::DONE: return true;
        case Followup::FAILED: return false;
        case Followup::UNCONFIRMED:
        case Followup::RETRY_FREE_PLANNING:  // 自由规划不再换规划方式。
          break;
      }
      throw std::runtime_error(
        "Free-planning retry execution unconfirmed; arm state unknown and not retried");
    };
    const auto grip = [&](double width) {
      const bool moved = motion_->moveGripperToJoints(gripperJoints(width));
      if (moved) {gripper_open = std::abs(width - open_width_) < 1e-6;}
      return moved;
    };

    try {
      stage(Action::Feedback::PREPARING, "Preparing object and tool targets");
      precheck = Action::Result::PRECHECK_PRECONDITION;
      const auto goal = handle->get_goal();
      const auto stamp = rclcpp::Time(goal->object_pose.header.stamp, node_->get_clock()->get_clock_type());
      if (stamp.nanoseconds() != 0 && max_age_ > 0) {
        const double age = (node_->now() - stamp).seconds();
        if (age < -0.1 || age > max_age_) {
          throw std::runtime_error("Object observation is stale or uses a different clock");
        }
      }
      const auto object = inBase(goal->object_pose);
      const auto place = inBase(goal->place_pose);
      // 保持物体姿态搬运时，夹持中心和物体中心具有相同的平移量。
      const tf2::Vector3 displacement(place.pose.position.x - object.pose.position.x,
        place.pose.position.y - object.pose.position.y,
        place.pose.position.z - object.pose.position.z + clearance_);
      auto placed_object = place;
      placed_object.pose.position.z += clearance_;
      // 仅有候选时提前准备场景，供候选筛选检查松爪空间。
      const bool scene_prepared = !goal->grasp_candidates.empty();
      moveit_msgs::msg::PlanningScene candidate_placement_scene;
      if (scene_prepared) {
        syncScene();
        scene_->prepare(goal->object_id, object, goal->object_dimensions, goal->class_id);
        candidate_placement_scene = scene_->placementScene(placed_object);
      }
      // 抓取姿态决定开合轴，因此物体投影宽度必须按抓取姿态算，不能固定用向下姿态。
      const auto grasp = resolveGrasp(*goal, object, displacement, candidate_placement_scene);
      publishGraspTarget(*handle, grasp);
      auto put = grasp.point + displacement;
      double width = graspWidth(object.pose, goal->object_dimensions, grasp.rotation);
      if (width_worst_case_) {
        // 取两种估计的较大值：姿态已知时不损失精度，未知时不会低估。
        const auto opening = tf2::quatRotate(grasp.rotation, tf2::Vector3(0, 1, 0));
        width = std::max(width, worstCaseWidth(goal->object_dimensions, opening));
      }
      if (width >= open_width_) {
        throw std::runtime_error("Object is wider than configured gripper opening");
      }
      const double closed_width = grasp.closed_width;
      const double release_width = std::min(open_width_, std::max(width, grasp_width_) + release_margin_);
      const tf2::Vector3 pick = grasp.point;
      // 固定工具朝向下，搬运不会改变物块姿态。
      tf2::Quaternion object_q, place_q;
      tf2::fromMsg(object.pose.orientation, object_q);
      tf2::fromMsg(place.pose.orientation, place_q);
      if (object_q.angleShortestPath(place_q) > 0.01) {
        throw std::runtime_error("This executor requires matching pick/place object orientation");
      }
      // 前提检查全部通过；此后的失败与预检前提无关。
      precheck = Action::Result::PRECHECK_NONE;
      result->grasp_source_used = grasp.source;
      // 接近方向由当前抓取姿态导出：固定向下时退化为世界 +Z，候选斜抓时沿其接近轴。
      const tf2::Vector3 approach = tf2::quatRotate(grasp.rotation, tf2::Vector3(0, 0, 1));
      // 沿接近轴退开的偏移：斜抓时不再让夹爪横着扫过支撑面。固定向下时与旧行为重合。
      const auto withdraw = [&](const tf2::Vector3 & p, double distance) {return p - approach * distance;};
      const auto pre_pick = withdraw(pick, approach_);
      const auto cleared = withdraw(pick, lift_);
      auto pre_put = withdraw(put, retreat_);
      const double safe_z = std::max({transport_z_, cleared.z(), pre_put.z()});
      // 退开点抬到搬运平面：先独立退出、再自由规划，避免斜姿态下沿世界 Z 扫碍邻物。
      const tf2::Vector3 lifted(cleared.x(), cleared.y(), safe_z);
      tf2::Vector3 pre_place(pre_put.x(), pre_put.y(), safe_z);
      recovery_ = RecoveryTarget{put, pre_place, release_width, grasp.rotation};

      // 无候选时仍按原传统路径在目标检查后准备场景。
      if (!scene_prepared) {
        syncScene();
        scene_->prepare(goal->object_id, object, goal->object_dimensions, goal->class_id);
      }
      stage(Action::Feedback::PICKING, "Opening, approaching and gripping " + goal->object_id);
      step("Open gripper", [&]() { return grip(open_width_); });
      const auto pre_place_tool = toolPose(pre_place, grasp.rotation, tool_to_tcp_, frame_);
      const auto put_tool = toolPose(put, grasp.rotation, tool_to_tcp_, frame_);
      // 单次 IK 未求出不代表物理不可达：记录阶段与工具目标位姿，供对照实验归因。
      const auto logTarget = [&](const char * stage_name, const geometry_msgs::msg::PoseStamped & pose) {
        RCLCPP_WARN(node_->get_logger(),
          "%s failed: tool pose (%.4f, %.4f, %.4f) quat (%.3f, %.3f, %.3f, %.3f) in %s",
          stage_name, pose.pose.position.x, pose.pose.position.y, pose.pose.position.z,
          pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
          pose.pose.orientation.w, pose.header.frame_id.c_str());
      };
      precheck = Action::Result::PRECHECK_PRE_GRASP_IK;
      if (!motion_->canReachPose(pre_place_tool)) {
        logTarget("Pre-grasp placement IK", pre_place_tool);
        result->unreachable_placement = true;
        throw std::runtime_error("Pre-grasp placement IK failed; choose another position before picking");
      }
      precheck = Action::Result::PRECHECK_PLACE_IK;
      const double depth_clearance = grasp.adaptive_depth ? kAdaptiveGripperClearance : 0.0;
      const auto release = motion_->canReleaseAt(put_tool, gripperJoints(closed_width),
        gripperJoints(release_width), scene_->placementScene(placed_object), depth_clearance);
      if (release != Motion::ReleaseCheck::OK) {
        if (release == Motion::ReleaseCheck::BLOCKED) {
          precheck = Action::Result::PRECHECK_RELEASE_SPACE;
          logTarget("Placement release space", put_tool);
          result->unreachable_placement = true;
          throw std::runtime_error("Gripper release space unavailable; choose another position before picking");
        }
        logTarget("Placement IK", put_tool);
        result->unreachable_placement = true;
        throw std::runtime_error("Placement IK failed; choose another position before picking");
      }
      RCLCPP_INFO(node_->get_logger(), "Placement release checked: width=%.4f m", release_width);
      // 两项预检都通过；此后的失败与放置预检无关。
      precheck = Action::Result::PRECHECK_NONE;
      step("Move to pre-grasp", [&]() { return move(pre_pick, grasp.rotation, false); });
      step("Descend to grasp", [&]() { return move(pick, grasp.rotation, true); });
      publishGraspMeasurement(*handle, grasp);
      step("Close gripper", [&]() {
        // The target may touch the fingers while closing, but stays in the world until
        // a close command was actually submitted. A planning rejection cannot create a load.
        const auto closed = motion_->commandGripper(gripperJoints(closed_width));
        if (closed == Motion::MotionResult::NOT_EXECUTED) {
          // 撤离本身也是运动：未下发可换规划方式，已下发但未确认时只报告，不得再发一条。
          bool retreated = false;
          if (!interrupted(handle)) {
            try {
              retreated = move(pre_pick, grasp.rotation, true);
            } catch (const std::exception & error) {
              RCLCPP_ERROR(node_->get_logger(), "Unload retreat: %s", error.what());
            }
          }
          throw std::runtime_error(retreated ? "Close gripper planning failed; retreated unloaded" :
            "Close gripper planning failed; no close command sent and retreat not confirmed");
        }
        gripper_open = false;
        holding_ = true;
        scene_->attach();  // Planning model, not proof of a physical grasp.
        if (closed != Motion::MotionResult::SUCCEEDED) {
          throw std::runtime_error("Close gripper execution unconfirmed; possible load retained");
        }
        return true;
      });

      stage(Action::Feedback::TRANSFERRING, "Withdrawing, lifting and transferring");
      const double carrying_since = node_->now().seconds();
      // 先沿接近轴退出夹持点：斜姿态下沿世界 Z 抬升等于用指板横扫物体与邻物。
      step("Withdraw from grasp", [&]() { return move(cleared, grasp.rotation, true); });
      step("Lift object", [&]() { return move(lifted, grasp.rotation, false); });

      // Use the cached lift observations before the payload leaves view. Do not wait for
      // new frames or infer seating or pitch from the reported object centre.
      std::vector<my_robot_interface::msg::DetectedObjectArray::ConstSharedPtr> history;
      {
        std::lock_guard<std::mutex> lock(observations_mutex_);
        history = observation_history_;
      }
      const tf2::Vector3 original_offset(object.pose.position.x - grasp.point.x(),
        object.pose.position.y - grasp.point.y(), object.pose.position.z - grasp.point.z());
      const auto expected_local = tf2::quatRotate(grasp.rotation.inverse(), original_offset);
      const auto & dimensions = goal->object_dimensions;
      const double radius = 0.5 * std::hypot(std::hypot(dimensions.x, dimensions.y), dimensions.z);
      const double gate = radius + candidate_max_offset_;
      const double now = node_->now().seconds();
      std::vector<my_robot_commander::HeldOffsetSample> samples;
      size_t ambiguous = 0, unavailable_tf = 0;
      for (const auto & observation : history) {
        const double stamp = rclcpp::Time(observation->header.stamp).seconds();
        if (observation->header.frame_id != frame_ || stamp <= carrying_since ||
          now - stamp < 0 || now - stamp > 1.0) {continue;}
        try {
          tf2::Transform base_to_tool;
          tf2::fromMsg(tf_buffer_.lookupTransform(frame_, tool_frame_,
            rclcpp::Time(observation->header.stamp)).transform, base_to_tool);
          const double tcp_rise = (base_to_tool * tool_to_tcp_).z() - pick.z();
          std::vector<my_robot_commander::HeldOffsetSample> eligible;
          for (const auto & item : observation->objects) {
            if (item.class_id != goal->class_id || item.tracking_uncertain) {continue;}
            const tf2::Vector3 size(item.dimensions.x, item.dimensions.y, item.dimensions.z);
            const tf2::Vector3 centre(item.pose.position.x, item.pose.position.y, item.pose.position.z);
            if (!my_robot_commander::finiteOffset(size) || size.x() <= 0 || size.y() <= 0 ||
              size.z() <= 0 || !my_robot_commander::finiteOffset(centre) ||
              std::abs(size.x() - dimensions.x) + std::abs(size.y() - dimensions.y) +
              std::abs(size.z() - dimensions.z) > 0.01) {continue;}
            const auto local = my_robot_commander::heldOffsetInTool(base_to_tool, tool_to_tcp_, centre);
            if ((local - expected_local).length() <= gate) {
              eligible.push_back({stamp, local, centre.z() - object.pose.position.z, tcp_rise});
            }
          }
          if (eligible.size() == 1) {samples.push_back(eligible.front());}
          else if (eligible.size() > 1) {++ambiguous;}
        } catch (const tf2::TransformException &) {++unavailable_tf;}
      }
      const double measurement_tolerance = 0.1 * std::min({dimensions.x, dimensions.y, dimensions.z});
      const auto measured = my_robot_commander::stableHeldOffset(samples, now, carrying_since,
        0.5, measurement_tolerance, expected_local, gate);
      using LiftEvidence = my_robot_commander::HeldLiftEvidence;
      // Stable offsets at a stopped wrist do not prove the object followed the lift.
      const double min_rise = 0.5 * std::min(dimensions.z, lifted.z() - pick.z());
      const auto lift_evidence = measured ? my_robot_commander::heldLiftEvidence(
        *measured, min_rise, measurement_tolerance) : LiftEvidence::UNKNOWN;
      const bool lift_confirmed = lift_evidence == LiftEvidence::LIFTED;
      const char * lift_status = lift_confirmed ? "lifted" :
        (lift_evidence == LiftEvidence::AT_SOURCE_HEIGHT ? "at_source_height" : "unknown");
      bool adjusted = false;
      const char * correction_status = !measured ? "no_stable_measurement" :
        (lift_confirmed ? "interrupted" : "lift_unconfirmed");
      if (measured && lift_confirmed && !interrupted(handle)) {
        const auto corrected = my_robot_commander::correctedPlacementXY(put, grasp.rotation,
          measured->latest.offset, original_offset, std::min(radius, candidate_max_offset_));
        correction_status = "offset_out_of_bounds";
        if (corrected) {
          const auto corrected_pre_put = withdraw(*corrected, retreat_);
          const tf2::Vector3 corrected_pre_place(corrected_pre_put.x(), corrected_pre_put.y(), safe_z);
          auto carrying = scene_->carryingScene();
          if (!carrying) {
            correction_status = "carrying_scene_unavailable";
          } else if (!motion_->canReachPoseInScene(
              toolPose(corrected_pre_place, grasp.rotation, tool_to_tcp_, frame_), *carrying))
          {
            correction_status = "carrying_transfer_ik_unconfirmed";
          } else if (motion_->canReleaseAt(toolPose(*corrected, grasp.rotation, tool_to_tcp_, frame_),
              gripperJoints(closed_width), gripperJoints(release_width),
              scene_->placementScene(std::move(*carrying), placed_object),
              depth_clearance) != Motion::ReleaseCheck::OK)
          {
            correction_status = "release_unconfirmed";
          } else {
            put = *corrected;
            pre_put = corrected_pre_put;
            pre_place = corrected_pre_place;
            recovery_ = RecoveryTarget{put, pre_place, release_width, grasp.rotation};
            adjusted = true;
            correction_status = "applied";
          }
        }
      }
      RCLCPP_INFO(node_->get_logger(),
        "Cached held offset: samples=%zu stable=%d applied=%d ambiguous=%zu tf_missing=%zu "
        "world_xy_correction_mm=(%.2f, %.2f) z_unchanged=true status=%s lift=%s",
        samples.size(), static_cast<int>(measured.has_value()), static_cast<int>(adjusted),
        ambiguous, unavailable_tf, (grasp.point.x() + displacement.x() - put.x()) * 1000.0,
        (grasp.point.y() + displacement.y() - put.y()) * 1000.0, correction_status, lift_status);
      step("Transfer object", [&]() { return move(pre_place, grasp.rotation, false); });

      stage(Action::Feedback::PLACING, "Lowering, releasing and retreating");
      // 下降分两段：先竖直落到沿轴接近点，再沿接近轴进给到放置位。
      step("Approach placement", [&]() { return move(pre_put, grasp.rotation, true); });
      step("Descend to place", [&]() { return move(put, grasp.rotation, true); });
      step("Release object", [&]() {
        if (!grip(release_width)) {return false;}
        gripper_open = true;  // 足够释放当前物体即可，不要求全开。
        holding_ = false;
        // 物理负载已结束；此后若场景解除附着失败，只剩 MoveIt 失步，不该重走放置路径。
        *recovery_ = RecoveryTarget{put, pre_place, release_width, grasp.rotation, true};
        try {
          scene_->release();
        } catch (const std::exception & error) {
          throw std::runtime_error(
            "Gripper opened but MoveIt attachment release failed: " + std::string(error.what()));
        }
        result->released = true;
        return true;
      });
      step("Retreat", [&]() { return move(pre_put, grasp.rotation, true); });
      result->success = true;
      result->message = "Motion sequence completed; object placement needs visual verification";
    } catch (const std::exception & error) {
      result->message = error.what();
      RCLCPP_WARN(node_->get_logger(), "%s", error.what());
    }
    bool touch_restored = true;
    try {
      scene_->restoreTouch();
    } catch (const std::exception & error) {
      touch_restored = false;
      result->success = false;
      result->message += "; restoring collision checks failed: " + std::string(error.what());
    }
    result->holding = holding_ || scene_->holding();
    result->ready_for_next_pick = touch_restored && !result->holding && gripper_open;
    result->precheck_failure = precheck;
    // 恢复目标随持物状态存亡：空载不留可用目标，带载保留给恢复服务；须在交还 busy_ 前定稿。
    if (!result->holding) {recovery_.reset();}
    busy_ = false;  // 在结果可见前交还执行权，避免下一请求撞上旧 busy。
    if (rclcpp::ok()) {
      if (handle->is_canceling()) {
        result->success = false;
        result->message = "Canceled after current motion; gripper state retained";
        handle->canceled(result);
      } else if (result->success) {
        handle->succeed(result);
      } else {
        handle->abort(result);
      }
    }
  }

  rclcpp::Node::SharedPtr node_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::unique_ptr<Motion> motion_;
  std::unique_ptr<Scene> scene_;
  std::mutex observations_mutex_;
  my_robot_interface::msg::DetectedObjectArray::ConstSharedPtr observations_;
  std::vector<my_robot_interface::msg::DetectedObjectArray::ConstSharedPtr> observation_history_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr target_tcp_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr selected_reference_pub_, measured_tcp_pub_;
  rclcpp::Subscription<my_robot_interface::msg::DetectedObjectArray>::SharedPtr objects_sub_;
  rclcpp::CallbackGroup::SharedPtr recovery_group_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr release_service_;
  rclcpp_action::Server<Action>::SharedPtr server_;
  rclcpp_action::Server<NamedAction>::SharedPtr named_server_;
  std::thread worker_;
  std::atomic<bool> busy_{false};
  std::atomic<bool> holding_{false};
  std::string frame_, tool_frame_;
  tf2::Vector3 tool_to_tcp_, offset_;
  tf2::Quaternion tool_rotation_;
  tf2::Quaternion candidate_roll_;
  double candidate_depth_fraction_, candidate_depth_offset_;
  double candidate_width_limit_;
  double candidate_max_tilt_deg_;
  double candidate_max_offset_;
  double candidate_height_margin_;
  bool candidate_centre_snap_;
  bool geometry_grasp_ranking_;
  bool width_worst_case_;
  std::vector<double> signs_;
  double approach_, lift_, transport_z_, clearance_, retreat_;
  double open_width_, grasp_width_, compression_, release_margin_, max_age_, tf_timeout_;
  struct RecoveryTarget
  {
    tf2::Vector3 tcp, above;
    double release_width;
    tf2::Quaternion rotation;
    bool scene_only = false;  // 夹爪已张开，只剩 MoveIt 附着待清理
  };
  // 与恢复服务线程共享：只在持有 busy_ 时读写；随持物状态存亡，确认释放后清除。
  std::optional<RecoveryTarget> recovery_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("pick_place_executor",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 2);
  executor.add_node(node);
  std::thread spin_thread([&]() { executor.spin(); });
  int result = 0;
  try {
    PickPlaceExecutor server(node);
    spin_thread.join();
  } catch (const std::exception & error) {
    if (rclcpp::ok()) {
      RCLCPP_ERROR(node->get_logger(), "%s", error.what());
      result = 1;
    }
  }
  executor.cancel();
  if (spin_thread.joinable()) {
    spin_thread.join();
  }
  rclcpp::shutdown();
  return result;
}

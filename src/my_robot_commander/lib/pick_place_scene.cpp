#include "my_robot_commander/pick_place_scene.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

#include <moveit/collision_detection/collision_matrix.h>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2/LinearMath/Quaternion.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace my_robot_commander
{
namespace
{
template<typename T>
T parameter(const rclcpp::Node::SharedPtr & node, const std::string & name, T fallback)
{
  return node->has_parameter(name) ? node->get_parameter(name).get_value<T>() :
         node->declare_parameter<T>(name, fallback);
}

moveit_msgs::msg::CollisionObject box(
  const std::string & id,
  const geometry_msgs::msg::PoseStamped & pose, const std::vector<double> & size)
{
  if (size.size() != 3 || !std::all_of(
      size.begin(), size.end(),
      [](double v) {return std::isfinite(v) && v > 0;}))
  {
    throw std::invalid_argument("Collision box dimensions must be three positive finite values");
  }
  moveit_msgs::msg::CollisionObject object;
  object.id = id;
  object.header = pose.header;
  object.pose = pose.pose;
  object.operation = object.ADD;
  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.BOX;
  primitive.dimensions.assign(size.begin(), size.end());
  object.primitives.push_back(primitive);
  // The primitive pose is relative to CollisionObject.pose in current MoveIt messages.
  geometry_msgs::msg::Pose primitive_pose;
  primitive_pose.orientation.w = 1.0;
  object.primitive_poses.push_back(primitive_pose);
  return object;
}
// Visual objectShape() creates one primitive centered at the reported pose.
bool containsCenter(const moveit_msgs::msg::CollisionObject & shape, const geometry_msgs::msg::Point & point)
{
  const auto & origin = shape.pose.position;
  tf2::Quaternion rotation;
  tf2::fromMsg(shape.pose.orientation, rotation);
  const auto p = tf2::quatRotate(rotation.inverse(),
    tf2::Vector3(point.x - origin.x, point.y - origin.y, point.z - origin.z));
  const auto & primitive = shape.primitives.front();
  using Primitive = shape_msgs::msg::SolidPrimitive;
  const auto & d = primitive.dimensions;
  if (primitive.type == Primitive::BOX) {
    return std::abs(p.x()) < d[0] / 2 && std::abs(p.y()) < d[1] / 2 && std::abs(p.z()) < d[2] / 2;
  }
  return primitive.type == Primitive::CYLINDER && std::hypot(p.x(), p.y()) < d[Primitive::CYLINDER_RADIUS] &&
         std::abs(p.z()) < d[Primitive::CYLINDER_HEIGHT] / 2;
}

constexpr uint32_t geometrySceneComponents()
{
  using Components = moveit_msgs::msg::PlanningSceneComponents;
  return Components::ROBOT_STATE | Components::ROBOT_STATE_ATTACHED_OBJECTS |
         Components::WORLD_OBJECT_GEOMETRY | Components::OCTOMAP | Components::TRANSFORMS |
         Components::ALLOWED_COLLISION_MATRIX | Components::LINK_PADDING_AND_SCALING;
}

moveit_msgs::msg::PlanningScene diff()
{
  moveit_msgs::msg::PlanningScene result;
  result.is_diff = true;
  result.robot_state.is_diff = true;
  return result;
}
}  // namespace

PickPlaceScene::PickPlaceScene(
  const rclcpp::Node::SharedPtr & node, tf2_ros::Buffer & tf,
  const std::string & frame, const std::string & tool_link)
: node_(node), tf_(tf), frame_(frame), tool_link_(tool_link)
{
  classes_ = my_robot_perception::loadCatalog(*node_);
  alias_distance_ = parameter(node_, "visual_alias_distance", 0.004);
  touch_links_ = parameter<std::vector<std::string>>(node_, "touch_links", {"link7", "link8"});
  get_scene_ = node_->create_client<moveit_msgs::srv::GetPlanningScene>("get_planning_scene");
  auto update = diff();
  collision_detection::AllowedCollisionMatrix matrix(collisionMatrix());
  for (const auto & name : parameter<std::vector<std::string>>(node_, "scene_boxes", {"ground"})) {
    const auto prefix = "scene." + name;
    const auto size = parameter<std::vector<double>>(node_, prefix + ".size", {2.0, 2.0, 0.02});
    const auto xyz = parameter<std::vector<double>>(node_, prefix + ".position", {0.0, 0.0, -0.01});
    const auto rpy = parameter<std::vector<double>>(node_, prefix + ".rpy", {0.0, 0.0, 0.0});
    if (xyz.size() != 3 || rpy.size() != 3) {
      throw std::invalid_argument("Collision box position/rpy must have three values");
    }
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = frame_;
    pose.pose.position.x = xyz[0]; pose.pose.position.y = xyz[1]; pose.pose.position.z = xyz[2];
    tf2::Quaternion q;
    q.setRPY(rpy[0], rpy[1], rpy[2]);
    pose.pose.orientation = tf2::toMsg(q);
    const auto id = "environment/" + name;
    update.world.collision_objects.push_back(box(id, pose, size));
    // 安装底座允许与支撑面接触，其他连杆仍做碰撞检查。
    if (name == "ground") {matrix.setEntry(id, "base_link", true);}
  }
  matrix.getMessage(update.allowed_collision_matrix);
  apply(update);
}

moveit_msgs::msg::PlanningScene PickPlaceScene::snapshot(
  uint32_t components, std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  if (!get_scene_->wait_for_service(timeout)) {
    throw std::runtime_error("MoveIt planning scene service unavailable");
  }
  auto request = std::make_shared<moveit_msgs::srv::GetPlanningScene::Request>();
  request->components.components = components;
  auto result = get_scene_->async_send_request(request);
  if (result.wait_until(deadline) != std::future_status::ready) {
    get_scene_->remove_pending_request(result);
    throw std::runtime_error("Planning scene query timed out");
  }
  return result.get()->scene;
}

moveit_msgs::msg::AllowedCollisionMatrix PickPlaceScene::collisionMatrix()
{
  return snapshot(moveit_msgs::msg::PlanningSceneComponents::ALLOWED_COLLISION_MATRIX)
         .allowed_collision_matrix;
}

std::optional<moveit_msgs::msg::PlanningScene> PickPlaceScene::carryingScene()
{
  if (held_id_.empty()) {return std::nullopt;}
  try {
    // Compensation is optional; do not spend seconds waiting for a scene while holding.
    auto scene = snapshot(geometrySceneComponents(), std::chrono::milliseconds(200));
    const auto & attached = scene.robot_state.attached_collision_objects;
    const auto & world = scene.world.collision_objects;
    const auto held = [&](const auto & item) {return item.id == held_id_;};
    const auto is_attached = [&](const auto & item) {return held(item.object);};
    if (scene.is_diff || scene.robot_state.is_diff ||
      std::count_if(attached.begin(), attached.end(), is_attached) != 1 ||
      std::find_if(attached.begin(), attached.end(), is_attached)->link_name != tool_link_ ||
      std::any_of(world.begin(), world.end(), held))
    {
      return std::nullopt;
    }
    return scene;
  } catch (const std::exception & error) {
    RCLCPP_WARN(node_->get_logger(), "Carrying scene unavailable: %s", error.what());
    return std::nullopt;
  }
}

moveit_msgs::msg::PlanningScene PickPlaceScene::placementScene(
  const geometry_msgs::msg::PoseStamped & object_pose)
{
  return placementScene(snapshot(geometrySceneComponents()), object_pose);
}

moveit_msgs::msg::PlanningScene PickPlaceScene::placementScene(
  moveit_msgs::msg::PlanningScene scene, const geometry_msgs::msg::PoseStamped & object_pose) const
{
  // Model release with the target at its placement pose, not also attached to the hand.
  // This is a local hypothetical snapshot: the live carrying attachment and every other
  // attached/world object must remain unchanged.
  auto & attached = scene.robot_state.attached_collision_objects;
  attached.erase(std::remove_if(attached.begin(), attached.end(),
    [&](const auto & object) {return object.object.id == target_id_;}), attached.end());
  auto & objects = scene.world.collision_objects;
  objects.erase(std::remove_if(objects.begin(), objects.end(),
    [&](const auto & object) {return object.id == target_id_;}), objects.end());
  auto target = target_;
  target.header = object_pose.header;
  target.pose = object_pose.pose;
  objects.push_back(target);
  return scene;
}

void PickPlaceScene::apply(const moveit_msgs::msg::PlanningScene & update)
{
  if (!scene_.applyPlanningScene(update)) {
    throw std::runtime_error("MoveIt rejected the planning scene update");
  }
}

void PickPlaceScene::sync(
  const my_robot_interface::msg::DetectedObjectArray::ConstSharedPtr & observations)
{
  if (!observations) {return;}
  const auto stamp = rclcpp::Time(observations->header.stamp, node_->get_clock()->get_clock_type());
  const double age = (node_->now() - stamp).seconds();
  if (stamp.nanoseconds() != 0 && (age < -0.1 || age > 2.0)) {return;}
  auto update = diff();
  std::map<std::string, size_t> visible;
  for (const auto & object : observations->objects) {++visible[object.object_id];}
  std::map<std::string, VisualShape> current;
  for (const auto & object : observations->objects) {
    if (object.object_id.empty() || object.object_id == held_id_ || object.tracking_uncertain ||
      visible.at(object.object_id) != 1) {continue;}
    try {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = observations->header;
      pose.pose = object.pose;
      const auto & p = pose.pose.position;
      const auto & q = pose.pose.orientation;
      const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(norm) || norm < 1e-9) {continue;}
      pose.pose.orientation.x /= norm; pose.pose.orientation.y /= norm;
      pose.pose.orientation.z /= norm; pose.pose.orientation.w /= norm;
      if (pose.header.frame_id != frame_) {
        pose = tf_.transform(pose, frame_, tf2::durationFromSec(0.1));
      }
      auto shape = objectShape(object.object_id, pose, object.dimensions, object.class_id);
      current.emplace(object.object_id, VisualShape{std::move(shape), object.class_id});
    } catch (const std::exception & error) {
      RCLCPP_WARN(node_->get_logger(), "Skipping invalid scene observation: %s", error.what());
    }
  }
  const auto color = [&](uint16_t id) {
    const auto entry = std::find_if(classes_.begin(), classes_.end(), [id](const auto & c) {return c.id == id;});
    return entry == classes_.end() ? 0 : static_cast<int>(entry->color);
  };
  std::map<std::string, std::vector<std::string>> replacements;
  std::map<std::string, size_t> old_matches;
  for (const auto & [id, fresh] : current) {
    for (const auto & [old_id, old] : visual_objects_) {
      if (old_id == held_id_ || visible.count(old_id)) {continue;}
      const auto & a = fresh.object.pose.position;
      const auto & b = old.object.pose.position;
      const bool near_alias = fresh.class_id == old.class_id &&
        std::hypot(a.x - b.x, a.y - b.y, a.z - b.z) < alias_distance_;
      using Primitive = shape_msgs::msg::SolidPrimitive;
      const auto fresh_type = fresh.object.primitives.front().type;
      const auto old_type = old.object.primitives.front().type;
      const bool box_and_cylinder = (fresh_type == Primitive::BOX && old_type == Primitive::CYLINDER) ||
        (fresh_type == Primitive::CYLINDER && old_type == Primitive::BOX);
      // An absent box/cylinder of the same color is a classification alias only if their interiors
      // mutually contain both centers. Mere overlap, missed detections and distinct colors do not suffice.
      const bool conflicting_class = box_and_cylinder && color(fresh.class_id) != 0 &&
        color(fresh.class_id) == color(old.class_id) &&
        containsCenter(fresh.object, b) && containsCenter(old.object, a);
      if (near_alias || conflicting_class) {
        replacements[id].push_back(old_id);
        ++old_matches[old_id];
      }
    }
  }
  std::vector<std::string> retired;
  for (const auto & [id, aliases] : replacements) {
    if (aliases.size() != 1 || old_matches.at(aliases.front()) != 1) {continue;}
    auto remove = visual_objects_.at(aliases.front()).object;
    retired.push_back(remove.id);
    remove.operation = remove.REMOVE;
    update.world.collision_objects.push_back(remove);
  }
  for (const auto & entry : current) {update.world.collision_objects.push_back(entry.second.object);}
  if (update.world.collision_objects.empty()) {return;}
  apply(update);
  for (const auto & id : retired) {
    RCLCPP_INFO(node_->get_logger(), "Replaced overlapping visual collision alias %s", id.c_str());
    visual_objects_.erase(id);
  }
  for (const auto & [id, fresh] : current) {visual_objects_.insert_or_assign(id, fresh);}
}

moveit_msgs::msg::CollisionObject PickPlaceScene::objectShape(
  const std::string & id, const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Vector3 & dimensions, uint16_t class_id) const
{
  const auto found = std::find_if(classes_.begin(), classes_.end(),
    [class_id](const auto & entry) {return entry.id == class_id;});
  auto object = box(id, pose, {dimensions.x, dimensions.y, dimensions.z});
  if (found == classes_.end()) {return object;}
  const auto & d = found->dimensions;
  auto & primitive = object.primitives.front();
  primitive.dimensions.assign(d.begin(), d.end());
  if (found->geometry == "cylinder") {
    primitive.type = primitive.CYLINDER;
    primitive.dimensions = {d[2], std::max(d[0], d[1]) / 2};  // height, radius
  } else if (found->geometry == "sphere") {
    primitive.type = primitive.SPHERE;
    primitive.dimensions = {*std::max_element(d.begin(), d.end()) / 2};
  }
  // 其他几何继续使用标称包围盒，不因缺少专用模型而排除目标。
  return object;
}

void PickPlaceScene::prepare(
  const std::string & id,
  const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Vector3 & dimensions,
  uint16_t class_id)
{
  target_id_ = id;
  target_ = objectShape(id, pose, dimensions, class_id);
  target_class_id_ = class_id;
  auto update = diff();
  update.world.collision_objects.push_back(target_);
  collision_detection::AllowedCollisionMatrix matrix(collisionMatrix());
  previous_touch_.clear();
  for (const auto & link : touch_links_) {
    collision_detection::AllowedCollision::Type type;
    previous_touch_[link] = matrix.getEntry(id, link, type) ?
      static_cast<int>(type == collision_detection::AllowedCollision::ALWAYS) : -1;
    matrix.setEntry(id, link, true);
  }
  matrix.getMessage(update.allowed_collision_matrix);
  apply(update);
  visual_objects_.insert_or_assign(id, VisualShape{target_, class_id});
}

void PickPlaceScene::attach()
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header = target_.header;
  pose.header.stamp = builtin_interfaces::msg::Time();
  pose.pose = target_.pose;
  pose = tf_.transform(pose, tool_link_, tf2::durationFromSec(0.1));
  moveit_msgs::msg::AttachedCollisionObject attached;
  attached.link_name = tool_link_;
  attached.touch_links = touch_links_;
  attached.object = target_;
  attached.object.header = pose.header;
  attached.object.pose = pose.pose;
  auto update = diff();
  // MoveIt 在附着 ADD 时自动从世界移除同名物体。
  update.robot_state.attached_collision_objects.push_back(attached);
  apply(update);
  held_id_ = target_id_;
  visual_objects_.erase(held_id_);
}

void PickPlaceScene::release()
{
  const auto attached = scene_.getAttachedObjects({held_id_});
  const auto found = attached.find(held_id_);
  if (found == attached.end()) {
    // 附着已被外部移除；同步本地记录，否则执行器会永久停在“带载”状态。
    RCLCPP_WARN(node_->get_logger(),
      "MoveIt attachment %s is already gone; cleared the local held record", held_id_.c_str());
    held_id_.clear();
    return;
  }
  auto object = found->second.object;
  geometry_msgs::msg::PoseStamped pose;
  pose.header = object.header;
  pose.header.stamp = builtin_interfaces::msg::Time();
  pose.pose = object.pose;
  pose = tf_.transform(pose, frame_, tf2::durationFromSec(0.1));
  object.header = pose.header;
  object.pose = pose.pose;
  object.operation = object.ADD;
  auto update = diff();
  auto remove = found->second;
  remove.object.operation = remove.object.REMOVE;
  update.robot_state.attached_collision_objects.push_back(remove);
  update.world.collision_objects.push_back(object);
  apply(update);
  visual_objects_.insert_or_assign(held_id_, VisualShape{object, target_class_id_});
  held_id_.clear();
}

void PickPlaceScene::restoreTouch()
{
  if (previous_touch_.empty()) {return;}
  auto update = diff();
  collision_detection::AllowedCollisionMatrix matrix(collisionMatrix());
  for (const auto & entry : previous_touch_) {
    if (entry.second < 0) {matrix.removeEntry(target_id_, entry.first);} else {
      matrix.setEntry(target_id_, entry.first, entry.second != 0);
    }
  }
  matrix.getMessage(update.allowed_collision_matrix);
  apply(update);
  previous_touch_.clear();
}

}  // namespace my_robot_commander

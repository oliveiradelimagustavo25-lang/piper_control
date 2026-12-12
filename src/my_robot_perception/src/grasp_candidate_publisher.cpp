// GraspNet 候选发布节点：消费现有观测链（objects/depth/labels），节流推理，
// 发布 /grasp/candidates。数据驱动降级：本节点死亡只影响候选链；
// /perception/objects 由 depth_localizer 独立发布，planner 行为自动退化为传统链路。
// 推理由一个常驻 conda Python 子进程（predict.py --serve）串行处理：模型只加载一次，
// 每个请求只付采样、前向和后处理的成本；进程边界与解释器隔离保持不变。

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <map>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "graspnet_worker.hpp"

#include <geometry_msgs/msg/pose_array.hpp>
#include <cv_bridge/cv_bridge.h>
#include <my_robot_interface/msg/detected_object_array.hpp>
#include <my_robot_interface/msg/grasp_candidate.hpp>
#include <my_robot_interface/msg/grasp_candidate_array.hpp>
#include <opencv2/imgcodecs.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace fs = std::filesystem;
using DetectedObjectArray = my_robot_interface::msg::DetectedObjectArray;
using GraspCandidate = my_robot_interface::msg::GraspCandidate;
using GraspCandidateArray = my_robot_interface::msg::GraspCandidateArray;

class GraspCandidatePublisher : public rclcpp::Node
{
public:
  GraspCandidatePublisher() : Node("grasp_candidate_publisher")
  {
    const auto depth_topic = declare_parameter<std::string>(
      "depth_topic", "/camera_sensor/depth/image_raw");
    const auto labels_topic = declare_parameter<std::string>(
      "labels_topic", "/perception/color_labels");
    const auto info_topic = declare_parameter<std::string>(
      "camera_info_topic", "/camera_sensor/camera_info");
    const auto objects_topic = declare_parameter<std::string>(
      "objects_topic", "/perception/objects");
    const auto candidates_topic = declare_parameter<std::string>(
      "candidates_topic", "/grasp/candidates");
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");
    sync_slop_ = declare_parameter<double>("sync_slop", 0.03);
    if (!std::isfinite(sync_slop_) || sync_slop_ <= 0) {
      throw std::invalid_argument("sync_slop must be positive");
    }
    min_interval_ = declare_parameter<double>("min_interval", 5.0);
    preferred_tilt_deg_ = declare_parameter<double>("preferred_tilt_deg", 25.0);
    if (!std::isfinite(preferred_tilt_deg_) || preferred_tilt_deg_ <= 0 || preferred_tilt_deg_ >= 90) {
      throw std::invalid_argument("preferred_tilt_deg must be between 0 and 90");
    }
    conda_python_ = declare_parameter<std::string>("conda_python", "");
    predict_script_ = declare_parameter<std::string>("predict_script", "");
    weights_ = declare_parameter<std::string>("weights", "");
    work_root_ = declare_parameter<std::string>("work_root", "/tmp/graspnet_candidates");
    // 单请求上限（含首次模型加载）；超时后终止并回收子进程，下个请求重新启动。
    request_timeout_ = declare_parameter<double>("request_timeout", 60.0);
    if (!std::isfinite(request_timeout_) || request_timeout_ <= 0) {
      throw std::invalid_argument("request_timeout must be positive");
    }
    min_pixels_ = declare_parameter<int>("min_pixels", 50);
    keep_work_dirs_ = declare_parameter<int>("keep_work_dirs", 2);
    if (keep_work_dirs_ < 0) {throw std::invalid_argument("keep_work_dirs must be non-negative");}
    // 每个目标保留前 K 个归属候选。top-1 常常偏心或腕部不可达，执行端需要备选。
    top_k_ = declare_parameter<int>("top_k", 5);
    if (top_k_ < 1) {
      throw std::invalid_argument("top_k must be at least 1");
    }
    if (min_interval_ < 1.0) {
      throw std::invalid_argument("min_interval must be >= 1 s");
    }
    if (min_pixels_ < 1) {
      throw std::invalid_argument("min_pixels must be positive");
    }

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    debug_poses_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("grasp/candidate_poses", 1);
    candidates_pub_ = create_publisher<GraspCandidateArray>(candidates_topic, 10);

    if (conda_python_.empty() || predict_script_.empty()) {
      RCLCPP_WARN(get_logger(),
        "conda_python/predict_script not set; candidate publishing disabled "
        "(observation-only mode, data-driven degrade applies)");
      enabled_ = false;
    } else if (!fs::exists(predict_script_)) {
      throw std::invalid_argument("predict_script does not exist: " + predict_script_);
    } else {
      startup_log_path_ = (fs::path(work_root_) / "predict.log").string();
      GraspnetWorker::Config config;
      config.python = conda_python_;
      config.script = predict_script_;
      config.weights = weights_;
      config.log_path = startup_log_path_;
      config.top_k = top_k_;
      config.request_timeout = request_timeout_;
      config.cancel = &running_;   // 节点退出时中断等待，不阻塞关停
      inference_worker_ = std::make_unique<GraspnetWorker>(config);
      RCLCPP_INFO(get_logger(), "GraspNet candidates enabled via %s (lazy worker, timeout %.0f s)",
        predict_script_.c_str(), request_timeout_);
    }

    const auto image_qos = rclcpp::SensorDataQoS().keep_last(30);
    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(depth_topic, image_qos,
      [this](Image::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        depths_.push_back(msg);
        if (depths_.size() > 30) {depths_.pop_front();}
      });
    labels_sub_ = create_subscription<sensor_msgs::msg::Image>(labels_topic, image_qos,
      [this](Image::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        labels_.push_back(msg);
        if (labels_.size() > 30) {labels_.pop_front();}
      });
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(info_topic, rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::CameraInfo::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        info_ = *msg;

      });
    objects_sub_ = create_subscription<DetectedObjectArray>(objects_topic, 10,
      [this](const DetectedObjectArray::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        pending_objects_ = msg;
      });

    worker_ = std::thread([this]() { loop(); });
  }

  ~GraspCandidatePublisher() override
  {
    running_ = false;
    if (worker_.joinable()) {
      worker_.join();
    }
  }

private:
  void loop()
  {
    while (running_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
      if (!enabled_ || !running_) {
        continue;
      }
      Image::ConstSharedPtr depth, labels;
      sensor_msgs::msg::CameraInfo info;
      DetectedObjectArray::ConstSharedPtr objects;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!pending_objects_ || info_.header.frame_id.empty()) {continue;}
        const auto elapsed = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - last_attempt_).count();
        if (last_attempt_.time_since_epoch().count() != 0 && elapsed < min_interval_) {continue;}
        const auto label = std::find_if(labels_.rbegin(), labels_.rend(), [&](const auto & image) {
          return image->header.stamp == pending_objects_->header.stamp &&
                 image->header.frame_id == info_.header.frame_id &&
                 image->width == info_.width && image->height == info_.height;
        });
        if (label == labels_.rend()) {continue;}
        labels = *label;
        const rclcpp::Time stamp(labels->header.stamp);
        double nearest = sync_slop_;
        for (const auto & image : depths_) {
          if (image->header.frame_id != labels->header.frame_id ||
            image->width != labels->width || image->height != labels->height) {continue;}
          const auto delta = std::abs((rclcpp::Time(image->header.stamp) - stamp).seconds());
          if (delta <= nearest) {depth = image; nearest = delta;}
        }
        if (!depth) {continue;}
        info = info_;
        objects = std::move(pending_objects_);
        last_attempt_ = std::chrono::steady_clock::now();
      }
      try {
        const auto depth_image = cv_bridge::toCvShare(depth, sensor_msgs::image_encodings::TYPE_32FC1);
        const auto label_image = cv_bridge::toCvShare(labels, sensor_msgs::image_encodings::MONO8);
        process(depth_image->image, label_image->image, info, *objects,
          rclcpp::Time(depth->header.stamp), depth->header.frame_id);
      } catch (const cv_bridge::Exception & error) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Candidate image conversion failed: %s", error.what());
      }
    }
  }

  void process(const cv::Mat & depth, const cv::Mat & labels,
               const sensor_msgs::msg::CameraInfo & info,
               const DetectedObjectArray & objects,
               const rclcpp::Time & stamp, const std::string & frame)
  {
    // base ← 相机光学系，取观测时刻 TF，不用最新位姿冒充。
    geometry_msgs::msg::TransformStamped transform;
    try {
      transform = tf_buffer_->lookupTransform(target_frame_, frame, stamp,
        rclcpp::Duration::from_seconds(0.3));
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "candidate TF unavailable: %s", error.what());
      return;
    }
    double m[4][4] = {{1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, 0, 1}};
    {
      tf2::Transform tf;
      tf2::fromMsg(transform.transform, tf);
      for (int row = 0; row < 3; ++row) {
        m[row][0] = tf.getBasis()[row][0];
        m[row][1] = tf.getBasis()[row][1];
        m[row][2] = tf.getBasis()[row][2];
        m[row][3] = tf.getOrigin()[row];
      }
    }
    // 类别 → 目标列表；掩码像素不足的类视为该帧目标不可见。
    std::map<int, std::vector<std::pair<std::string, geometry_msgs::msg::Point>>> classes;
    try {
      tf2::Transform objects_to_target = tf2::Transform::getIdentity();
      if (objects.header.frame_id != target_frame_) {
        tf2::fromMsg(tf_buffer_->lookupTransform(target_frame_, objects.header.frame_id,
          rclcpp::Time(objects.header.stamp), rclcpp::Duration::from_seconds(0.3)).transform,
          objects_to_target);
      }
      for (const auto & object : objects.objects) {
        if (object.tracking_uncertain) {continue;}
        const auto & p = object.pose.position;
        const auto center = objects_to_target * tf2::Vector3(p.x, p.y, p.z);
        geometry_msgs::msg::Point point;
        point.x = center.x(); point.y = center.y(); point.z = center.z();
        classes[object.class_id].push_back({object.object_id, point});
      }
    } catch (const tf2::TransformException & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Candidate object TF unavailable: %s", error.what());
      return;
    }
    std::vector<std::pair<int, const std::vector<std::pair<std::string,
      geometry_msgs::msg::Point>> *>> visible;
    for (const auto & entry : classes) {
      if (cv::countNonZero(labels == entry.first) >= min_pixels_) {
        visible.push_back({entry.first, &entry.second});
      } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "class %d has < %d mask pixels; skipped this tick",
          entry.first, min_pixels_);
      }
    }
    if (visible.empty()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "no visible target class; candidates skipped this tick");
      return;
    }

    const uint64_t seq = ++sequence_;   // 请求序号：仍是 manifest 的 seed 与 item id 来源
    // 目录号与请求 seed 分开：每个请求必须是本次原子新建的空目录，不能读到上一轮或
    // 跨重启遗留在同名目录里的旧输出。已存在的目录/同名文件一律跳过，绝不删除。
    std::string dir_error;
    const fs::path dir = graspnet_request::create_fresh_dir(
      work_root_, next_dir_index_, kMaxDirProbes, &dir_error);
    if (dir.empty()) {
      RCLCPP_ERROR(get_logger(), "%s", dir_error.c_str());
      return;
    }
    owned_dirs_.push_back(dir);
    // 失败请求也受 keep_work_dirs 约束，长期断流也不会无限积累；只回收本次运行自己
    // 创建的目录，keep_work_dirs=0（capture）全部保留。
    graspnet_request::prune_owned_dirs(owned_dirs_, static_cast<size_t>(keep_work_dirs_));
    const auto depth_path = (dir / "depth.f32").string();
    const auto labels_path = (dir / "labels.png").string();
    const auto manifest_path = (dir / "manifest.json").string();
    const auto results_path = (dir / "results.json").string();
    const auto proposals_path = (dir / "proposals.txt").string();
    const auto request_log_path = (dir / "predict.log").string();

    // 深度原始 float32（行优先）；labels 走 PNG；点云反投影由 predict.py 完成。
    std::ofstream raw(depth_path, std::ios::binary);
    for (int row = 0; row < depth.rows; ++row) {
      raw.write(reinterpret_cast<const char *>(depth.ptr(row)),
        static_cast<std::streamsize>(depth.cols * depth.elemSize()));
    }
    raw.close();
    if (!raw) {
      RCLCPP_ERROR(get_logger(), "failed to write %s", depth_path.c_str());
      return;
    }
    if (!cv::imwrite(labels_path, labels)) {
      RCLCPP_ERROR(get_logger(), "failed to write %s", labels_path.c_str());
      return;
    }

    const double stamp_seconds = stamp.seconds();
    std::ostringstream manifest;
    manifest << std::setprecision(9);
    manifest << "{\"params\": {\"sample_mode\": \"masked_voxel\", \"n_points\": 20000, "
             << "\"seed\": " << seq << ", \"voxel_m\": 0.001, "
             << "\"collision_cloud\": \"scene\", \"collision_points_max\": 80000, "
             << "\"collision_voxel\": 0.01, \"approach_dist\": 0.05, "
             << "\"collision_thresh\": 0.01, \"width_max\": 0.07, "
             << "\"preferred_tilt_deg\": " << preferred_tilt_deg_ << ", "
             << "\"attrib_tol_m\": 0.02}, \"items\": [";
    bool first_item = true;
    for (const auto & entry : visible) {
      if (!first_item) {
        manifest << ", ";
      }
      first_item = false;
      manifest << "{\"id\": \"" << seq << "/class" << entry.first << "\", "
               << "\"depth_raw\": \"" << depth_path << "\", "
               << "\"shape\": [" << depth.rows << ", " << depth.cols << "], "
               << "\"labels\": \"" << labels_path << "\", "
               << "\"class\": " << entry.first << ", "
               << "\"K\": {\"fx\": " << info.k[0] << ", \"fy\": " << info.k[4]
               << ", \"cx\": " << info.k[2] << ", \"cy\": " << info.k[5] << "}, "
               << "\"M\": [";
      for (int row = 0; row < 4; ++row) {
        manifest << (row ? ", " : "") << "[";
        for (int col = 0; col < 4; ++col) {
          manifest << (col ? ", " : "") << m[row][col];
        }
        manifest << "]";
      }
      manifest << "], \"targets\": [";
      bool first_target = true;
      for (const auto & target : *entry.second) {
        if (!first_target) {
          manifest << ", ";
        }
        first_target = false;
        manifest << "{\"body\": \"" << target.first << "\", \"center\": ["
                 << target.second.x << ", " << target.second.y << ", "
                 << target.second.z << "]}";
      }
      manifest << "], \"stamp\": " << stamp_seconds << "}";
    }
    manifest << "]}";
    std::ofstream manifest_file(manifest_path);
    manifest_file << manifest.str();
    manifest_file.close();
    if (!manifest_file) {
      RCLCPP_ERROR(get_logger(), "failed to write %s", manifest_path.c_str());
      return;
    }

    const builtin_interfaces::msg::Time observation_stamp = stamp;
    RCLCPP_INFO(get_logger(), "inference request %llu: %zu class item(s), stamp=%d.%09u, manifest=%s",
      static_cast<unsigned long long>(seq), visible.size(), observation_stamp.sec,
      observation_stamp.nanosec, manifest_path.c_str());
    GraspnetWorker::Reply reply;
    std::string failure;
    const auto request_started = std::chrono::steady_clock::now();
    if (!inference_worker_->run(manifest_path, results_path, proposals_path,
      request_log_path, &reply, &failure))
    {
      RCLCPP_WARN(get_logger(), "inference request %llu failed: %s; see %s",
        static_cast<unsigned long long>(seq), failure.c_str(), request_log_path.c_str());
      return;
    }
    const double request_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - request_started).count();
    RCLCPP_INFO(get_logger(),
      "request %llu inference ok in %.0f ms (worker %.0f ms, %d item(s), %d error(s), load %.0f ms, warmup %.0f ms)",
      static_cast<unsigned long long>(seq), request_ms, reply.elapsed_ms, reply.items,
      reply.item_errors, reply.load_ms, reply.warmup_ms);

    // 解析行式候选：BEST <item> <object_id> <rank> <x y z> <qx qy qz qw> <width> <score>
    // 同一 object_id 的多条已按 score 降序写出，按出现顺序分组即可。
    std::ifstream proposals(proposals_path);
    if (!proposals) {
      RCLCPP_WARN(get_logger(), "request %llu proposals unreadable: %s",
        static_cast<unsigned long long>(seq), proposals_path.c_str());
      return;
    }
    std::string line;
    std::vector<GraspCandidateArray> batches;
    std::map<std::string, size_t> batch_of;
    int published = 0;
    while (std::getline(proposals, line)) {
      std::istringstream stream(line);
      std::string tag;
      stream >> tag;
      if (tag != "BEST") {
        continue;
      }
      int index = -1, rank = -1;
      std::string body;
      double x = 0, y = 0, z = 0, qx = 0, qy = 0, qz = 0, qw = 0, width = 0, score = 0;
      stream >> index >> body >> rank >> x >> y >> z >> qx >> qy >> qz >> qw >> width >> score;
      if (rank < 0) {
        continue;   // 该目标本轮无归属候选（目标归属判定，不等于可执行）
      }
      GraspCandidate candidate;
      candidate.header.stamp = stamp;
      candidate.object_id = body;
      candidate.tcp_pose.header.stamp = stamp;
      candidate.tcp_pose.header.frame_id = target_frame_;
      candidate.tcp_pose.pose.position.x = x;
      candidate.tcp_pose.pose.position.y = y;
      candidate.tcp_pose.pose.position.z = z;
      candidate.tcp_pose.pose.orientation.x = qx;
      candidate.tcp_pose.pose.orientation.y = qy;
      candidate.tcp_pose.pose.orientation.z = qz;
      candidate.tcp_pose.pose.orientation.w = qw;
      candidate.width = width;
      candidate.score = score;
      const auto found = batch_of.find(body);
      if (found == batch_of.end()) {
        const auto observed = std::find_if(objects.objects.begin(), objects.objects.end(),
          [&](const auto & object) {return object.object_id == body && !object.tracking_uncertain;});
        if (observed == objects.objects.end()) {continue;}
        GraspCandidateArray batch;
        batch.header.stamp = stamp;
        batch.header.frame_id = target_frame_;
        batch.object_id = body;
        batch.observed_center.header = objects.header;
        batch.observed_center.point = observed->pose.position;
        batch.candidates.push_back(candidate);
        batch_of[body] = batches.size();
        batches.push_back(std::move(batch));
      } else {
        batches[found->second].candidates.push_back(candidate);
      }
      ++published;
    }
    geometry_msgs::msg::PoseArray poses;
    poses.header.stamp = stamp;
    poses.header.frame_id = target_frame_;
    for (const auto & batch : batches) {
      for (const auto & candidate : batch.candidates) {poses.poses.push_back(candidate.tcp_pose.pose); }
      candidates_pub_->publish(batch);
      const auto & best = batch.candidates.front().tcp_pose.pose.position;
      RCLCPP_INFO(get_logger(), "candidates for %s: %zu, best tcp (%.4f, %.4f, %.4f) width %.1f mm",
        batch.object_id.c_str(), batch.candidates.size(), best.x, best.y, best.z,
        batch.candidates.front().width * 1000);
    }
    debug_poses_pub_->publish(poses);
    RCLCPP_INFO(get_logger(), "request %llu published %d candidate(s) in %zu batch(es)",
      static_cast<unsigned long long>(seq), published, batches.size());
  }

  using Image = sensor_msgs::msg::Image;
  std::mutex mutex_;
  std::deque<Image::ConstSharedPtr> depths_, labels_;
  sensor_msgs::msg::CameraInfo info_;
  DetectedObjectArray::ConstSharedPtr pending_objects_;
  bool enabled_ = true;
  std::atomic<bool> running_{true};
  std::chrono::steady_clock::time_point last_attempt_{};
  uint64_t sequence_ = 0;

  std::string target_frame_, conda_python_, predict_script_, weights_, work_root_;
  std::string startup_log_path_;
  double min_interval_ = 5.0, sync_slop_ = 0.03;
  double preferred_tilt_deg_ = 25.0, request_timeout_ = 60.0;
  int min_pixels_ = 50, keep_work_dirs_ = 2, top_k_ = 5;
  // 目录号与请求 seed（sequence_）分开；下一次探测的目录号与本次运行拥有的目录列表。
  int64_t next_dir_index_ = 0;
  std::deque<fs::path> owned_dirs_;
  static constexpr int kMaxDirProbes = 10000;
  std::unique_ptr<GraspnetWorker> inference_worker_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr debug_poses_pub_;
  rclcpp::Publisher<GraspCandidateArray>::SharedPtr candidates_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_, labels_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<DetectedObjectArray>::SharedPtr objects_sub_;
  std::thread worker_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GraspCandidatePublisher>());
  rclcpp::shutdown();
  return 0;
}

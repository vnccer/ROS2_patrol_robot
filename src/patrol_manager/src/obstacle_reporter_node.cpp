#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>

#include "patrol_interfaces/msg/incident.hpp"
#include "patrol_manager/retreat_selector.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/exceptions.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

// 订阅 /scan，检测车头正前方近距障碍物，防抖并冷却后终端报警；
// 在 retreat 模式下结合 TF 位姿与后向激光净空，动态选择车后方安全点或车尾反方向退避点上报 /patrol/incidents。
class ObstacleReporterNode : public rclcpp::Node {
public:
  explicit ObstacleReporterNode(const std::string &node_name) : Node(node_name) {
    // 核心参数全部支持命令行 / launch 覆盖，仿真与 FishBot 真机无需改代码重编
    publish_incident_ = this->declare_parameter<bool>("publish_incident", true);
    threshold_m_ = static_cast<float>(this->declare_parameter<double>("threshold_m", 1.20));
    half_angle_rad_ = static_cast<float>(this->declare_parameter<double>("half_angle_rad", 0.26));
    rear_half_angle_rad_ = static_cast<float>(this->declare_parameter<double>("rear_half_angle_rad", 0.26));
    angle_offset_rad_ = static_cast<float>(this->declare_parameter<double>("angle_offset_rad", 0.0));
    min_valid_range_m_ = static_cast<float>(this->declare_parameter<double>("min_valid_range_m", 0.15));
    min_close_rays_ = std::max(1, static_cast<int>(this->declare_parameter<int>("min_close_rays", 3)));
    required_hits_ = std::max(1, static_cast<int>(this->declare_parameter<int>("required_hits", 3)));
    cooldown_sec_ = this->declare_parameter<double>("cooldown_sec", 20.0);
    global_frame_ = this->declare_parameter<std::string>("global_frame", "map");
    robot_base_frame_ = this->declare_parameter<std::string>("robot_base_frame", "base_link");

    retreat_cfg_.fallback.x = this->declare_parameter<double>("retreat_x", 1.0);
    retreat_cfg_.fallback.y = this->declare_parameter<double>("retreat_y", 1.0);
    retreat_cfg_.min_safe_point_dist_m = this->declare_parameter<double>("min_safe_point_dist_m", 0.50);
    retreat_cfg_.min_rear_cos = this->declare_parameter<double>("min_rear_cos", 0.25);
    retreat_cfg_.enable_dynamic_retreat = this->declare_parameter<bool>("enable_dynamic_retreat", true);
    retreat_cfg_.dynamic_retreat_dist_m = this->declare_parameter<double>("dynamic_retreat_dist_m", 0.90);
    retreat_cfg_.min_dynamic_retreat_m = this->declare_parameter<double>("min_dynamic_retreat_m", 0.35);
    retreat_cfg_.rear_clearance_margin_m = this->declare_parameter<double>("rear_clearance_margin_m", 0.35);

    if (!std::isfinite(threshold_m_) || threshold_m_ <= 0.0f ||
        !std::isfinite(half_angle_rad_) || half_angle_rad_ <= 0.0f ||
        !std::isfinite(rear_half_angle_rad_) || rear_half_angle_rad_ <= 0.0f ||
        !std::isfinite(angle_offset_rad_) ||
        !std::isfinite(min_valid_range_m_) || min_valid_range_m_ < 0.0f ||
        !std::isfinite(cooldown_sec_) || cooldown_sec_ < 0.0 ||
        !std::isfinite(retreat_cfg_.fallback.x) || !std::isfinite(retreat_cfg_.fallback.y) ||
        !std::isfinite(retreat_cfg_.min_rear_cos) ||
        retreat_cfg_.min_rear_cos < 0.0 || retreat_cfg_.min_rear_cos > 1.0) {
      throw std::runtime_error("invalid obstacle_reporter_node parameter range");
    }

    const auto epoch_sec = std::chrono::duration_cast<std::chrono::seconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    run_tag_ = std::to_string(epoch_sec % 100000) + "-" + std::to_string(getpid());

    const auto raw_safe_points =
      this->declare_parameter<std::vector<double>>("safe_points", std::vector<double>{});
    if (raw_safe_points.size() % 2 != 0) {
      throw std::runtime_error("safe_points must be x,y coordinate pairs");
    }
    for (size_t i = 0; i < raw_safe_points.size(); i += 2) {
      if (!std::isfinite(raw_safe_points[i]) || !std::isfinite(raw_safe_points[i + 1])) {
        throw std::runtime_error("safe_points contains nonfinite coordinate");
      }
      retreat_cfg_.safe_points.push_back({raw_safe_points[i], raw_safe_points[i + 1]});
    }

    // 雷达发布端是 BEST_EFFORT，必须用 SensorDataQoS 才能匹配
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
        on_scan(m);
      });

    if (publish_incident_) {
      incident_pub_ = this->create_publisher<patrol_interfaces::msg::Incident>(
        "/patrol/incidents", 10);
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    }

    RCLCPP_INFO(
      this->get_logger(),
      "ObstacleReporter started (mode=%s, threshold=%.2f m, half_angle=%.2f rad, min_close_rays=%d, required_hits=%d, cooldown=%.1f s, safe_points=%zu, dynamic_retreat=%s[%.2f m], fallback=(%.2f, %.2f)).",
      publish_incident_ ? "retreat" : "bypass",
      threshold_m_, half_angle_rad_, min_close_rays_, required_hits_, cooldown_sec_,
      retreat_cfg_.safe_points.size(),
      retreat_cfg_.enable_dynamic_retreat ? "on" : "off",
      retreat_cfg_.dynamic_retreat_dist_m,
      retreat_cfg_.fallback.x, retreat_cfg_.fallback.y);
  }

private:
  // 读取最新 map -> base_link 位姿；失败时返回空并交由 RetreatSelector 降级至静态兜底点
  std::optional<patrol::Pose2D> lookup_robot_pose() {
    if (!tf_buffer_) {
      return std::nullopt;
    }
    try {
      const auto tf = tf_buffer_->lookupTransform(
        global_frame_, robot_base_frame_, tf2::TimePointZero);
      const auto &t = tf.transform.translation;
      const auto &q = tf.transform.rotation;
      const double yaw = std::atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      return patrol::Pose2D{t.x, t.y, yaw};
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000,
        "TF lookup %s -> %s failed, falling back to fixed retreat point: %s",
        global_frame_.c_str(), robot_base_frame_.c_str(), ex.what());
      return std::nullopt;
    }
  }

  static double monotonic_now() {
    return std::chrono::duration<double>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  // 激光回调：1) 统计正前方近距命中与车尾后向净空 -> 2) 多光束 + 连续帧防抖 -> 3) 冷却后报警/上报
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
    constexpr float kPi = 3.14159265358979323846f;
    constexpr float kTwoPi = 2.0f * kPi;
    bool found_front = false;
    int close_rays = 0;
    float front_min = std::numeric_limits<float>::infinity();
    const float valid_min =
      (std::isfinite(scan->range_min) && scan->range_min > min_valid_range_m_)
        ? scan->range_min
        : min_valid_range_m_;
    const bool valid_range_max = std::isfinite(scan->range_max) && scan->range_max > valid_min;

    bool found_rear = false;
    float rear_min = valid_range_max ? scan->range_max : 0.0f;

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      // 扣除安装偏置并归一到 [-pi, pi]，0 为车头正前，±pi 为车尾正后
      float angle = scan->angle_min + static_cast<float>(i) * scan->angle_increment - angle_offset_rad_;
      angle = std::remainder(angle, kTwoPi);
      const float abs_angle = std::fabs(angle);
      const float r = scan->ranges[i];

      if (abs_angle <= half_angle_rad_) {
        if (!std::isfinite(r) || r < valid_min || (valid_range_max && r > scan->range_max)) {
          continue;
        }
        if (r < threshold_m_) {
          ++close_rays;
        }
        if (r < front_min) {
          front_min = r;
          found_front = true;
        }
      } else if (publish_incident_ && valid_range_max && (kPi - abs_angle) <= rear_half_angle_rad_) {
        if (std::isfinite(r) && r >= valid_min && r <= scan->range_max) {
          rear_min = std::min(rear_min, r);
          found_rear = true;
        } else if (std::isinf(r) && r > 0.0f) {
          // +inf 表示雷达最大量程内无遮挡，按 range_max 计入净空
          found_rear = true;
        }
      }
    }

    if (found_front) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "front_min = %.2f m (close_rays=%d)", front_min, close_rays);
    }

    // 多光束 + 连续帧防抖：过滤单点噪点与细椅子腿，只要有一帧未达标就清零
    if (found_front && close_rays >= min_close_rays_) {
      ++hit_count_;
    } else {
      hit_count_ = 0;
    }

    // 早返回：未达到连续帧数，或仍在冷却期内，直接退出
    if (hit_count_ < required_hits_) {
      return;
    }
    const double now_mono = monotonic_now();
    if (has_reported_ && (now_mono - last_report_mono_) < cooldown_sec_) {
      return;
    }

    ++trigger_count_;
    last_report_mono_ = now_mono;
    has_reported_ = true;
    hit_count_ = 0;
    const std::optional<double> rear_clearance =
      found_rear ? std::optional<double>(static_cast<double>(rear_min)) : std::nullopt;
    handle_detection(front_min, close_rays, rear_clearance);
  }

  // 终端报警，并按模式决定仅报警绕障或动态选择安全撤离点向 mission_manager 发布高优工单
  void handle_detection(float front_min, int close_rays, std::optional<double> rear_min_dist) {
    if (!publish_incident_) {
      RCLCPP_WARN(
        this->get_logger(),
        "OBSTACLE DETECTED #%d! front_min = %.2f m (close_rays=%d) -> [mode=bypass] alarm only, keeping patrol for Nav2 backup & replan",
        trigger_count_, front_min, close_rays);
      return;
    }

    const auto pose = lookup_robot_pose();
    const auto choice = patrol::select_retreat_target(retreat_cfg_, pose, rear_min_dist);
    const double rear_log = rear_min_dist ? *rear_min_dist : -1.0;

    char pose_ctx[96];
    if (pose) {
      std::snprintf(
        pose_ctx, sizeof(pose_ctx), "dist=%.2f m, pose=(%.2f, %.2f, %.2f)",
        choice.distance_m, pose->x, pose->y, pose->yaw);
    } else {
      std::snprintf(pose_ctx, sizeof(pose_ctx), "TF unavailable");
    }
    RCLCPP_WARN(
      this->get_logger(),
      "OBSTACLE DETECTED #%d! front_min = %.2f m (close_rays=%d, rear_min=%.2f m) -> [mode=retreat] strategy=%s evacuate to (%.2f, %.2f) [%s]",
      trigger_count_, front_min, close_rays, rear_log,
      patrol::retreat_strategy_name(choice.strategy),
      choice.target.x, choice.target.y, pose_ctx);

    patrol_interfaces::msg::Incident m;
    m.id = "obstacle-" + run_tag_ + "-" + std::to_string(trigger_count_);
    m.priority = 50;
    m.target.header.stamp = this->now();
    m.target.header.frame_id = global_frame_;
    m.target.pose.position.x = choice.target.x;
    m.target.pose.position.y = choice.target.y;
    m.target.pose.orientation.w = 1.0;
    m.ttl_sec = 30.0;
    m.handling_sec = 2.0;
    m.description = std::string("front obstacle detected (") +
      patrol::retreat_strategy_name(choice.strategy) + ")";
    incident_pub_->publish(m);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<patrol_interfaces::msg::Incident>::SharedPtr incident_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;

  bool publish_incident_{true};
  float threshold_m_{1.20f};
  float half_angle_rad_{0.26f};
  float rear_half_angle_rad_{0.26f};
  float angle_offset_rad_{0.0f};
  float min_valid_range_m_{0.15f};
  int min_close_rays_{3};
  int required_hits_{3};
  double cooldown_sec_{20.0};
  std::string global_frame_{"map"};
  std::string robot_base_frame_{"base_link"};
  patrol::RetreatConfig retreat_cfg_;

  int hit_count_{0};
  int trigger_count_{0};
  bool has_reported_{false};
  double last_report_mono_{0.0};
  std::string run_tag_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<ObstacleReporterNode>("obstacle_reporter_node");
    rclcpp::spin(node);
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("obstacle_reporter_node"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

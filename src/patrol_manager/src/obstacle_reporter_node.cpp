#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "patrol_interfaces/msg/incident.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

// 订阅 /scan，检测车头正前方近距障碍物，防抖并冷却后向 /patrol/incidents 上报报警
class ObstacleReporterNode : public rclcpp::Node {
public:
  explicit ObstacleReporterNode(const std::string &node_name) : Node(node_name) {
    // 核心参数全部支持命令行 / launch 覆盖，仿真与 FishBot 真机无需改代码重编
    threshold_m_ = static_cast<float>(this->declare_parameter<double>("threshold_m", 1.20));
    half_angle_rad_ = static_cast<float>(this->declare_parameter<double>("half_angle_rad", 0.26));
    angle_offset_rad_ = static_cast<float>(this->declare_parameter<double>("angle_offset_rad", 0.0));
    min_valid_range_m_ = static_cast<float>(this->declare_parameter<double>("min_valid_range_m", 0.15));
    min_close_rays_ = std::max(1, static_cast<int>(this->declare_parameter<int>("min_close_rays", 3)));
    required_hits_ = this->declare_parameter<int>("required_hits", 3);
    cooldown_sec_ = this->declare_parameter<double>("cooldown_sec", 20.0);
    retreat_x_ = this->declare_parameter<double>("retreat_x", 1.0);
    retreat_y_ = this->declare_parameter<double>("retreat_y", 1.0);

    // 雷达发布端是 BEST_EFFORT，必须用 SensorDataQoS 才能匹配
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
        on_scan(m);
      });

    incident_pub_ = this->create_publisher<patrol_interfaces::msg::Incident>(
      "/patrol/incidents", 10);

    RCLCPP_INFO(
      this->get_logger(),
      "ObstacleReporter started (threshold=%.2f m, half_angle=%.2f rad, min_close_rays=%d, required_hits=%d, cooldown=%.1f s, retreat=(%.2f, %.2f)).",
      threshold_m_, half_angle_rad_, min_close_rays_, required_hits_, cooldown_sec_, retreat_x_, retreat_y_);
  }

private:
  // 激光回调：1) 统计正前方近距命中光束数 -> 2) 多光束 + 连续帧防抖 -> 3) 冷却后上报
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan) {
    bool found = false;
    int close_rays = 0;
    float min_dist = scan->range_max + 1.0f;
    const float valid_min = std::max(scan->range_min, min_valid_range_m_);

    for (size_t i = 0; i < scan->ranges.size(); ++i) {
      // 扣除安装偏置并归一到 [-pi, pi]，兼容 [-pi, pi] 与 [0, 2pi] 雷达
      float angle = scan->angle_min + static_cast<float>(i) * scan->angle_increment - angle_offset_rad_;
      angle = std::atan2(std::sin(angle), std::cos(angle));
      if (angle < -half_angle_rad_ || angle > half_angle_rad_) {
        continue;
      }

      const float r = scan->ranges[i];
      if (!std::isfinite(r) || r < valid_min || r > scan->range_max) {
        continue;
      }
      if (r < threshold_m_) {
        ++close_rays;
      }
      if (r < min_dist) {
        min_dist = r;
        found = true;
      }
    }

    if (found) {
      RCLCPP_INFO_THROTTLE(
        this->get_logger(), *this->get_clock(), 500,
        "front_min = %.2f m (close_rays=%d)", min_dist, close_rays);
    }

    // 多光束 + 连续帧防抖：过滤单点噪点与细椅子腿，只要有一帧未达标就清零
    if (found && close_rays >= min_close_rays_) {
      ++hit_count_;
    } else {
      hit_count_ = 0;
    }

    // 早返回：未达到连续帧数，或仍在冷却期内，直接退出
    if (hit_count_ < required_hits_) {
      return;
    }
    const auto now = this->now();
    if (has_reported_ && (now - last_report_time_).seconds() < cooldown_sec_) {
      return;
    }

    ++trigger_count_;
    last_report_time_ = now;
    has_reported_ = true;
    hit_count_ = 0;
    publish_incident(min_dist, close_rays);
  }

  // 打包并发布高优报警工单给 mission_manager
  void publish_incident(float min_dist, int close_rays) {
    RCLCPP_WARN(
      this->get_logger(),
      "OBSTACLE DETECTED #%d! front_min = %.2f m (close_rays=%d) -> retreat (%.2f, %.2f)",
      trigger_count_, min_dist, close_rays, retreat_x_, retreat_y_);

    patrol_interfaces::msg::Incident m;
    m.id = "obstacle-" + std::to_string(trigger_count_);
    m.priority = 50;
    m.target.header.frame_id = "map";
    m.target.pose.position.x = retreat_x_;
    m.target.pose.position.y = retreat_y_;
    m.target.pose.orientation.w = 1.0;
    m.ttl_sec = 30.0;
    m.handling_sec = 2.0;
    m.description = "front obstacle detected";
    incident_pub_->publish(m);
  }

  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<patrol_interfaces::msg::Incident>::SharedPtr incident_pub_;

  float threshold_m_{1.20f};
  float half_angle_rad_{0.26f};
  float angle_offset_rad_{0.0f};
  float min_valid_range_m_{0.15f};
  int min_close_rays_{3};
  int required_hits_{3};
  double cooldown_sec_{20.0};
  double retreat_x_{1.0};
  double retreat_y_{1.0};

  int hit_count_{0};
  int trigger_count_{0};
  bool has_reported_{false};
  rclcpp::Time last_report_time_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ObstacleReporterNode>("obstacle_reporter_node");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}


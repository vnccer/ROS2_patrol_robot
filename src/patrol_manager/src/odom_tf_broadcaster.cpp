#include <cmath>
#include <exception>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

// 订阅真机 /odom（BEST_EFFORT），实时广播 odom -> base_footprint 动态 TF，
// 并以 RELIABLE QoS 转发至 /odom_reliable，解决 Nav2 (controller_server / bt_navigator) 订阅 /odom 的 QoS 不兼容问题
class OdomTfBroadcaster : public rclcpp::Node {
public:
  explicit OdomTfBroadcaster(const std::string &node_name) : Node(node_name) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    odom_reliable_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom_reliable", 10);
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        on_odom(msg);
      });
    RCLCPP_INFO(
      this->get_logger(),
      "OdomTfBroadcaster started: /odom (BEST_EFFORT) -> /tf + /odom_reliable (RELIABLE)");
  }

private:
  void on_odom(nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    const auto &p = msg->pose.pose.position;
    const auto &q = msg->pose.pose.orientation;
    const auto &lin = msg->twist.twist.linear;
    const auto &ang = msg->twist.twist.angular;
    const double q_norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(q_norm) || q_norm < 0.5 || q_norm > 1.5 ||
        !std::isfinite(lin.x) || !std::isfinite(lin.y) || !std::isfinite(ang.z)) {
      return;
    }

    // 用香橙派本机时钟重打时间戳，消除 ESP32 micro-ROS 里程计 ~40~80ms 时钟滞后导致的
    // AMCL 拒收 2D Pose Estimate（extrapolation into the future）与 RViz2 丢弃激光帧
    const auto stamp = this->now();
    auto reliable_msg = *msg;
    reliable_msg.header.stamp = stamp;
    odom_reliable_pub_->publish(reliable_msg);

    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = stamp;
    t.header.frame_id = msg->header.frame_id.empty() ? "odom" : msg->header.frame_id;
    t.child_frame_id = msg->child_frame_id.empty() ? "base_footprint" : msg->child_frame_id;
    t.transform.translation.x = p.x;
    t.transform.translation.y = p.y;
    t.transform.translation.z = p.z;
    t.transform.rotation = q;

    tf_broadcaster_->sendTransform(t);
  }

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_reliable_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<OdomTfBroadcaster>("odom_tf_broadcaster"));
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("odom_tf_broadcaster"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

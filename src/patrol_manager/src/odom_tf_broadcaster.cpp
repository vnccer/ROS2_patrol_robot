#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

// 订阅真机 /odom（BEST_EFFORT），实时广播 odom -> base_footprint 动态 TF
class OdomTfBroadcaster : public rclcpp::Node {
public:
  explicit OdomTfBroadcaster(const std::string &node_name) : Node(node_name) {
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        on_odom(msg);
      });
    RCLCPP_INFO(this->get_logger(), "OdomTfBroadcaster started: /odom -> /tf");
  }

private:
  void on_odom(nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    const auto &p = msg->pose.pose.position;
    const auto &q = msg->pose.pose.orientation;
    const double q_norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
        !std::isfinite(q_norm) || q_norm < 0.5) {
      return;
    }

    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = msg->header.stamp;
    t.header.frame_id = msg->header.frame_id.empty() ? "odom" : msg->header.frame_id;
    t.child_frame_id = msg->child_frame_id.empty() ? "base_footprint" : msg->child_frame_id;
    t.transform.translation.x = p.x;
    t.transform.translation.y = p.y;
    t.transform.translation.z = p.z;
    t.transform.rotation = q;

    tf_broadcaster_->sendTransform(t);
  }

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdomTfBroadcaster>("odom_tf_broadcaster"));
  rclcpp::shutdown();
  return 0;
}
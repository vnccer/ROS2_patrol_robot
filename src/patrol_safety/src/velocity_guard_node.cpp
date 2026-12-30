#include <chrono>
#include <csignal>
#include <exception>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "patrol_safety/guard_policy.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"

using namespace std::chrono_literals;

// 信号仅请求退出，让当前回调完成后再补发最终零速指令并关闭 ROS 上下文。
static volatile std::sig_atomic_t stop_requested = 0;

static void request_stop(int) {
  stop_requested = 1;
}

static double steady_now() {
  return std::chrono::duration<double>(
           std::chrono::steady_clock::now().time_since_epoch())
    .count();
}

// 底盘唯一的速度出口：导航速度指令、运动许可、里程计、激光雷达 4 路均新鲜才限幅放行。
class VelocityGuard : public rclcpp::Node {
public:
  VelocityGuard() : Node("velocity_guard") {
    const double max_linear = declare_parameter<double>("max_linear", 0.26);
    const double max_angular = declare_parameter<double>("max_angular", 1.0);
    const double watchdog_sec = declare_parameter<double>("watchdog_sec", 0.5);
    policy_ = patrol_safety::GuardPolicy(max_linear, max_angular, watchdog_sec);

    pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "nav_cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        policy_.velocity(msg->linear.x, msg->angular.z, steady_now());
      });
    permit_sub_ = create_subscription<std_msgs::msg::Bool>(
      "patrol/motion_permit", 10,
      [this](std_msgs::msg::Bool::ConstSharedPtr msg) {
        policy_.permit(msg->data, steady_now());
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        on_odom(msg);
      });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        on_scan(msg);
      });

    // 安全门控必须基于单调时钟稳态运行，不受 use_sim_time / /clock 停顿影响。
    timer_ = create_wall_timer(50ms, [this]() {
      tick();
    });

    RCLCPP_INFO(
      get_logger(),
      "VelocityGuard started (max_linear=%.2f m/s, max_angular=%.2f rad/s, watchdog=%.2f s).",
      policy_.max_linear(), policy_.max_angular(), policy_.timeout());
  }

  void stop_motion() {
    if (timer_) {
      timer_->cancel();
    }
    policy_.permit(false, steady_now());
    if (rclcpp::ok() && pub_) {
      pub_->publish(geometry_msgs::msg::Twist{});
    }
  }

private:
  void on_odom(nav_msgs::msg::Odometry::ConstSharedPtr msg) {
    const auto &p = msg->pose.pose.position;
    const auto &q = msg->pose.pose.orientation;
    if (patrol_safety::is_valid_odometry(p.x, p.y, q.x, q.y, q.z, q.w)) {
      policy_.mark_odom(steady_now());
    }
  }

  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
    if (patrol_safety::has_valid_scan(msg->ranges, msg->range_min, msg->range_max)) {
      policy_.mark_scan(steady_now());
    }
  }

  void tick() {
    const auto cmd = policy_.output(steady_now());
    geometry_msgs::msg::Twist msg;
    msg.linear.x = cmd.linear;
    msg.angular.z = cmd.angular;
    pub_->publish(msg);
  }

  patrol_safety::GuardPolicy policy_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr vel_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr permit_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);
  try {
    auto node = std::make_shared<VelocityGuard>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (rclcpp::ok() && !stop_requested) {
      executor.spin_once(100ms);
    }
    if (rclcpp::ok()) {
      node->stop_motion();
    }
    executor.remove_node(node);
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("velocity_guard"), "%s", e.what());
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}

#include <memory>
#include <string>
#include <chrono>

#include "std_msgs/msg/string.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

class HeartbeatNode : public rclcpp::Node {
public:
  explicit HeartbeatNode(const std::string &node_name) : Node(node_name) {
    RCLCPP_INFO(this->get_logger(), "Heartbeat node started");

    heartbeat_pub_ = this->create_publisher<std_msgs::msg::String>("/heartbeat", 10);
    heartbeat_timer_ = this->create_wall_timer(
      std::chrono::seconds(2),
      [this]() {
        publish_heartbeat();
      });

    command_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/patrol/command", 10,
      [this](std_msgs::msg::String::ConstSharedPtr m) {
        on_command(m);
      });

    reset_count_service_ = this->create_service<std_srvs::srv::Trigger>(
      "/heartbeat/reset_count",
      [this](
        std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response
      ) {
        command_received_count_ = 0;
        response->success = true;
        response->message = "command received reset.";
      });
  }

private:
  void publish_heartbeat() {
    std_msgs::msg::String msg;
    msg.data = "ALIVE";
    heartbeat_pub_->publish(msg);
  }

  void on_command(std_msgs::msg::String::ConstSharedPtr m) {
    ++command_received_count_;

    if (m->data != last_command_) {
      RCLCPP_INFO(
        this->get_logger(),
        "received=%u command=%s",
        command_received_count_,
        m->data.c_str());
      last_command_ = m->data;
    }
  }

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr heartbeat_pub_;
  rclcpp::TimerBase::SharedPtr heartbeat_timer_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_count_service_;
  unsigned int command_received_count_{0};
  std::string last_command_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<HeartbeatNode>("heartbeat_node");
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

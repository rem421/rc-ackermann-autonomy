// Copyright 2026 Remigiusz Lesny
// Deterministic C++17 priority command velocity arbiter for ROS 2 Jazzy.
// Priority order: E-Stop (100) > Keyboard Teleop (50) > Autonomous Navigation (10) > Idle Stop (0).

#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"

namespace rc_autonomy {

class TwistMuxNode : public rclcpp::Node {
public:
  TwistMuxNode() : Node("twist_mux_node") {
    rate_hz_ = this->declare_parameter<double>("rate_hz", 20.0);
    teleop_timeout_s_ = this->declare_parameter<double>("teleop_timeout_s", 0.5);
    nav_timeout_s_ = this->declare_parameter<double>("nav_timeout_s", 0.5);

    estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/estop", rclcpp::QoS(10),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg->data != estop_active_) {
            estop_active_ = msg->data;
            RCLCPP_WARN(
                get_logger(), "E-Stop state changed -> %s",
                estop_active_ ? "ENGAGED (STOP)" : "RELEASED");
          }
        });

    teleop_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_teleop", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          last_teleop_ = *msg;
          last_teleop_time_ = this->now();
          has_teleop_ = true;
        });

    nav_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_nav", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          last_nav_ = *msg;
          last_nav_time_ = this->now();
          has_nav_ = true;
        });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", rclcpp::QoS(10));
    source_pub_ = this->create_publisher<std_msgs::msg::String>("/active_cmd_source", rclcpp::QoS(10));

    const auto period_ms = std::chrono::milliseconds(
        static_cast<int>(std::lround(1000.0 / std::clamp(rate_hz_, 5.0, 100.0))));
    timer_ = this->create_wall_timer(period_ms, std::bind(&TwistMuxNode::arbitrate, this));

    RCLCPP_INFO(
        get_logger(),
        "twist_mux_node ready at %.1f Hz (priorities: E-Stop > Teleop [%.2fs] > Nav [%.2fs])",
        rate_hz_, teleop_timeout_s_, nav_timeout_s_);
  }

private:
  void arbitrate() {
    const auto now = this->now();
    geometry_msgs::msg::Twist out{};
    std::string source = "IDLE";

    if (estop_active_) {
      source = "ESTOP";
    } else if (has_teleop_ && (now - last_teleop_time_).seconds() <= teleop_timeout_s_) {
      out = last_teleop_;
      source = "TELEOP";
    } else if (has_nav_ && (now - last_nav_time_).seconds() <= nav_timeout_s_) {
      out = last_nav_;
      source = "NAV";
    }

    cmd_pub_->publish(out);

    if (source != last_source_) {
      RCLCPP_INFO(get_logger(), "Active command source: %s", source.c_str());
      last_source_ = source;
    }

    std_msgs::msg::String src_msg;
    src_msg.data = source;
    source_pub_->publish(src_msg);
  }

  double rate_hz_ = 20.0;
  double teleop_timeout_s_ = 0.5;
  double nav_timeout_s_ = 0.5;

  bool estop_active_ = false;
  bool has_teleop_ = false;
  bool has_nav_ = false;
  geometry_msgs::msg::Twist last_teleop_{};
  geometry_msgs::msg::Twist last_nav_{};
  rclcpp::Time last_teleop_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_nav_time_{0, 0, RCL_ROS_TIME};
  std::string last_source_ = "INIT";

  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr teleop_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr source_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace rc_autonomy

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_autonomy::TwistMuxNode>());
  rclcpp::shutdown();
  return 0;
}

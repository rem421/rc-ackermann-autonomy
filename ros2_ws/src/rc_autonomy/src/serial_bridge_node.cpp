// Copyright 2026 Remigiusz Lesny
// C++17 UART bridge translating ROS 2 /cmd_vel (Twist) into framed ASCII "<v,delta>\n"
// packets for Arduino Pro Mini (115200 bps, 8N1) with watchdog and graceful shutdown.

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <string>
#include <termios.h>
#include <unistd.h>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace rc_autonomy {

class SerialBridgeNode : public rclcpp::Node {
public:
  SerialBridgeNode() : Node("serial_bridge_node") {
    serial_port_ = this->declare_parameter<std::string>("serial_port", "/dev/arduino_rc");
    baudrate_ = this->declare_parameter<int>("baudrate", 115200);
    wheelbase_m_ = this->declare_parameter<double>("wheelbase_m", 0.26);
    max_speed_mps_ = this->declare_parameter<double>("max_speed_mps", 1.5);
    max_steer_rad_ = this->declare_parameter<double>("max_steer_rad", 0.50);
    cmd_timeout_s_ = this->declare_parameter<double>("cmd_timeout_s", 0.5);
    rate_hz_ = this->declare_parameter<double>("rate_hz", 20.0);

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          last_twist_ = *msg;
          last_cmd_time_ = this->now();
          has_cmd_ = true;
        });

    tx_debug_pub_ = this->create_publisher<std_msgs::msg::String>(
        "/serial_bridge/tx_frame", rclcpp::QoS(10));

    openSerial();

    const auto period_ms = std::chrono::milliseconds(
        static_cast<int>(std::lround(1000.0 / std::clamp(rate_hz_, 5.0, 50.0))));
    tx_timer_ = this->create_wall_timer(period_ms, std::bind(&SerialBridgeNode::sendLoop, this));

    RCLCPP_INFO(
        get_logger(),
        "serial_bridge_node ready (port=%s, %d bps, L=%.2fm, v_max=%.2fm/s, delta_max=%.2frad)",
        serial_port_.c_str(), baudrate_, wheelbase_m_, max_speed_mps_, max_steer_rad_);
  }

  ~SerialBridgeNode() override {
    // Graceful shutdown: always send neutral stop frame before closing UART.
    if (fd_ >= 0) {
      const char *stop_frame = "<0.000,0.000>\n";
      const ssize_t n = ::write(fd_, stop_frame, std::strlen(stop_frame));
      (void)n;
      ::tcdrain(fd_);
      ::close(fd_);
      fd_ = -1;
    }
  }

private:
  speed_t toBaudConstant(int baud) const {
    switch (baud) {
      case 9600: return B9600;
      case 19200: return B19200;
      case 38400: return B38400;
      case 57600: return B57600;
      case 115200:
      default: return B115200;
    }
  }

  bool openSerial() {
    if (fd_ >= 0) {
      return true;
    }
    fd_ = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
      RCLCPP_WARN_THROTTLE(
          get_logger(), *this->get_clock(), 5000,
          "Serial port %s unavailable (%s); running in dry-run telemetry mode until connected.",
          serial_port_.c_str(), std::strerror(errno));
      return false;
    }

    struct termios tty{};
    if (::tcgetattr(fd_, &tty) != 0) {
      ::close(fd_);
      fd_ = -1;
      return false;
    }

    ::cfmakeraw(&tty);
    const speed_t spd = toBaudConstant(baudrate_);
    ::cfsetispeed(&tty, spd);
    ::cfsetospeed(&tty, spd);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
      ::close(fd_);
      fd_ = -1;
      return false;
    }

    RCLCPP_INFO(get_logger(), "Connected to Arduino serial port %s at %d bps",
                serial_port_.c_str(), baudrate_);
    return true;
  }

  double twistToSteeringAngle(double v, double omega) const {
    if (std::abs(omega) < 1e-4) {
      return 0.0;
    }
    double delta = 0.0;
    if (std::abs(v) > 0.05) {
      // Bicycle Ackermann kinematic relation: tan(delta) = omega * L / v
      delta = std::atan((omega * wheelbase_m_) / v);
    } else {
      // Allow stationary steering checks during keyboard teleop
      delta = omega;
    }
    return std::clamp(delta, -max_steer_rad_, max_steer_rad_);
  }

  void sendLoop() {
    const auto now = this->now();
    double v = 0.0;
    double delta = 0.0;

    if (has_cmd_ && (now - last_cmd_time_).seconds() <= cmd_timeout_s_) {
      v = std::clamp(last_twist_.linear.x, -max_speed_mps_, max_speed_mps_);
      delta = twistToSteeringAngle(v, last_twist_.angular.z);
    }

    char frame[64];
    const int len = std::snprintf(frame, sizeof(frame), "<%.3f,%.3f>\n", v, delta);
    if (len <= 0) {
      return;
    }

    std_msgs::msg::String dbg;
    dbg.data = std::string(frame, static_cast<size_t>(len - 1));
    tx_debug_pub_->publish(dbg);

    if (fd_ < 0) {
      if ((now - last_reconnect_time_).seconds() >= 2.0) {
        last_reconnect_time_ = now;
        openSerial();
      }
      return;
    }

    const ssize_t written = ::write(fd_, frame, static_cast<size_t>(len));
    if (written < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
      RCLCPP_WARN(get_logger(), "Serial write error (%s); closing and will retry.",
                  std::strerror(errno));
      ::close(fd_);
      fd_ = -1;
    }
  }

  std::string serial_port_;
  int baudrate_ = 115200;
  double wheelbase_m_ = 0.26;
  double max_speed_mps_ = 1.5;
  double max_steer_rad_ = 0.50;
  double cmd_timeout_s_ = 0.5;
  double rate_hz_ = 20.0;

  int fd_ = -1;
  bool has_cmd_ = false;
  geometry_msgs::msg::Twist last_twist_{};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_reconnect_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr tx_debug_pub_;
  rclcpp::TimerBase::SharedPtr tx_timer_;
};

}  // namespace rc_autonomy

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_autonomy::SerialBridgeNode>());
  rclcpp::shutdown();
  return 0;
}

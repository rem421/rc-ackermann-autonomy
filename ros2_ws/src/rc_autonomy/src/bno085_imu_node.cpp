// Copyright 2026 Remigiusz Lesny
// Native C++17 ROS 2 Jazzy driver for Adafruit BNO085 9-DOF IMU over Linux I2C
// using the official CEVA SH-2 sensor hub library.

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <memory>
#include <string>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

extern "C" {
#include "sh2.h"
#include "sh2_SensorValue.h"
#include "sh2_err.h"
#include "sh2_hal.h"
}

namespace rc_autonomy {

class Bno085ImuNode : public rclcpp::Node {
public:
  Bno085ImuNode() : Node("bno085_imu_node") {
    i2c_device_ = this->declare_parameter<std::string>("i2c_device", "/dev/i2c-1");
    i2c_address_ = static_cast<uint8_t>(this->declare_parameter<int>("i2c_address", 0x4A));
    frame_id_ = this->declare_parameter<std::string>("frame_id", "imu_link");
    rate_hz_ = this->declare_parameter<double>("rate_hz", 50.0);
    use_magnetometer_ = this->declare_parameter<bool>("use_magnetometer", false);
    use_linear_acceleration_ = this->declare_parameter<bool>("use_linear_acceleration", true);

    if (rate_hz_ <= 0.0 || rate_hz_ > 200.0) {
      RCLCPP_WARN(get_logger(), "Clamping rate_hz (%.1f) to [1.0, 200.0] Hz", rate_hz_);
      rate_hz_ = std::clamp(rate_hz_, 1.0, 200.0);
    }

    // Reliable QoS matches both Reliable (rviz2, ros2 topic echo) and BestEffort (SensorDataQoS) subscribers.
    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", rclcpp::QoS(10));
    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/imu/pose", rclcpp::QoS(10));

    // Configure static HAL callbacks with a back-pointer to this node instance.
    hal_ctx_.hal.open = &Bno085ImuNode::halOpen;
    hal_ctx_.hal.close = &Bno085ImuNode::halClose;
    hal_ctx_.hal.read = &Bno085ImuNode::halRead;
    hal_ctx_.hal.write = &Bno085ImuNode::halWrite;
    hal_ctx_.hal.getTimeUs = &Bno085ImuNode::halGetTimeUs;
    hal_ctx_.owner = this;

    if (!initSensor()) {
      throw std::runtime_error("Failed to initialize BNO085 on " + i2c_device_);
    }

    // Poll SH-2 service routine at 500 Hz (2 ms) to drain SHTP frames cleanly without blocking shutdown.
    service_timer_ = this->create_wall_timer(
        std::chrono::milliseconds(2),
        std::bind(&Bno085ImuNode::serviceCallback, this));

    RCLCPP_INFO(
        get_logger(),
        "BNO085 IMU ready on %s (addr 0x%02X) at %.1f Hz | frame='%s' | mode=%s | accel=%s",
        i2c_device_.c_str(), i2c_address_, rate_hz_, frame_id_.c_str(),
        use_magnetometer_ ? "ROTATION_VECTOR (9-DOF)" : "GAME_ROTATION_VECTOR (6-DOF, mag-free)",
        use_linear_acceleration_ ? "LINEAR_ACCELERATION" : "RAW_ACCELEROMETER");
  }

  ~Bno085ImuNode() override {
    if (sh2_opened_) {
      sh2_close();
      sh2_opened_ = false;
    }
  }

private:
  struct HalContext {
    sh2_Hal_t hal{};
    Bno085ImuNode *owner = nullptr;
    int fd = -1;
    std::chrono::steady_clock::time_point t0{};
  };

  bool initSensor() {
    const int open_status = sh2_open(&hal_ctx_.hal, &Bno085ImuNode::onAsyncEvent, this);
    if (open_status != SH2_OK) {
      RCLCPP_ERROR(get_logger(), "sh2_open failed with code %d", open_status);
      return false;
    }
    sh2_opened_ = true;

    sh2_ProductIds_t prod_ids{};
    if (sh2_getProdIds(&prod_ids) == SH2_OK && prod_ids.numEntries > 0) {
      for (unsigned i = 0; i < prod_ids.numEntries; ++i) {
        const auto &e = prod_ids.entry[i];
        RCLCPP_INFO(
            get_logger(), "BNO085 FW Part %u: v%u.%u.%u (build %u)",
            e.swPartNumber, e.swVersionMajor, e.swVersionMinor, e.swVersionPatch, e.swBuildNumber);
      }
    } else {
      RCLCPP_WARN(get_logger(), "Could not read BNO085 product IDs; continuing.");
    }

    sh2_setSensorCallback(&Bno085ImuNode::onSensorEvent, this);
    // Clear the initial reset event emitted during sh2_open() before configuring reports.
    reset_requested_ = false;
    return enableReports();
  }

  bool enableReports() {
    sh2_SensorConfig_t cfg{};
    cfg.changeSensitivityEnabled = false;
    cfg.wakeupEnabled = false;
    cfg.changeSensitivityRelative = false;
    cfg.alwaysOnEnabled = false;
    cfg.changeSensitivity = 0;
    cfg.batchInterval_us = 0;
    cfg.sensorSpecific = 0;
    cfg.reportInterval_us = static_cast<uint32_t>(std::lround(1'000'000.0 / rate_hz_));

    const sh2_SensorId_t rot_id =
        use_magnetometer_ ? SH2_ROTATION_VECTOR : SH2_GAME_ROTATION_VECTOR;
    const sh2_SensorId_t accel_id =
        use_linear_acceleration_ ? SH2_LINEAR_ACCELERATION : SH2_ACCELEROMETER;

    bool ok = true;
    if (sh2_setSensorConfig(rot_id, &cfg) != SH2_OK) {
      RCLCPP_ERROR(get_logger(), "Failed to enable rotation vector report (0x%02X)", rot_id);
      ok = false;
    }
    if (sh2_setSensorConfig(SH2_GYROSCOPE_CALIBRATED, &cfg) != SH2_OK) {
      RCLCPP_ERROR(get_logger(), "Failed to enable calibrated gyroscope report");
      ok = false;
    }
    if (sh2_setSensorConfig(accel_id, &cfg) != SH2_OK) {
      RCLCPP_ERROR(get_logger(), "Failed to enable acceleration report (0x%02X)", accel_id);
      ok = false;
    }
    return ok;
  }

  void serviceCallback() {
    if (reset_requested_) {
      reset_requested_ = false;
      RCLCPP_WARN(get_logger(), "BNO085 reset detected; re-enabling sensor reports.");
      enableReports();
    }
    sh2_service();
  }

  void handleSensorEvent(const sh2_SensorEvent_t *event) {
    sh2_SensorValue_t val{};
    if (sh2_decodeSensorEvent(&val, event) != SH2_OK) {
      return;
    }

    if (val.sensorId == SH2_GYROSCOPE_CALIBRATED) {
      gx_ = val.un.gyroscope.x;
      gy_ = val.un.gyroscope.y;
      gz_ = val.un.gyroscope.z;
      has_gyro_ = true;
      return;
    }

    if (val.sensorId == SH2_LINEAR_ACCELERATION) {
      ax_ = val.un.linearAcceleration.x;
      ay_ = val.un.linearAcceleration.y;
      az_ = val.un.linearAcceleration.z;
      has_accel_ = true;
      return;
    }

    if (val.sensorId == SH2_ACCELEROMETER) {
      ax_ = val.un.accelerometer.x;
      ay_ = val.un.accelerometer.y;
      az_ = val.un.accelerometer.z;
      has_accel_ = true;
      return;
    }

    double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
    bool got_orientation = false;

    if (!use_magnetometer_ && val.sensorId == SH2_GAME_ROTATION_VECTOR) {
      qx = val.un.gameRotationVector.i;
      qy = val.un.gameRotationVector.j;
      qz = val.un.gameRotationVector.k;
      qw = val.un.gameRotationVector.real;
      got_orientation = true;
    } else if (use_magnetometer_ && val.sensorId == SH2_ROTATION_VECTOR) {
      qx = val.un.rotationVector.i;
      qy = val.un.rotationVector.j;
      qz = val.un.rotationVector.k;
      qw = val.un.rotationVector.real;
      got_orientation = true;
    }

    if (!got_orientation) {
      return;
    }

    const double norm = std::sqrt(qx * qx + qy * qy + qz * qz + qw * qw);
    if (norm < 1e-6) {
      return;
    }
    qx /= norm;
    qy /= norm;
    qz /= norm;
    qw /= norm;

    sensor_msgs::msg::Imu msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = frame_id_;

    msg.orientation.x = qx;
    msg.orientation.y = qy;
    msg.orientation.z = qz;
    msg.orientation.w = qw;

    msg.angular_velocity.x = gx_;
    msg.angular_velocity.y = gy_;
    msg.angular_velocity.z = gz_;

    msg.linear_acceleration.x = ax_;
    msg.linear_acceleration.y = ay_;
    msg.linear_acceleration.z = az_;

    // Conservative diagonal covariances for robot_localization EKF
    msg.orientation_covariance = {
        0.0025, 0.0, 0.0,
        0.0, 0.0025, 0.0,
        0.0, 0.0, 0.0050};

    if (has_gyro_) {
      msg.angular_velocity_covariance = {
          0.0004, 0.0, 0.0,
          0.0, 0.0004, 0.0,
          0.0, 0.0, 0.0004};
    } else {
      msg.angular_velocity_covariance[0] = -1.0;
    }

    if (has_accel_) {
      msg.linear_acceleration_covariance = {
          0.04, 0.0, 0.0,
          0.0, 0.04, 0.0,
          0.0, 0.0, 0.04};
    } else {
      msg.linear_acceleration_covariance[0] = -1.0;
    }

    imu_pub_->publish(msg);

    // Publish orientation as PoseStamped for built-in RViz2 Axes visualization without extra plugins.
    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header = msg.header;
    pose_msg.pose.orientation = msg.orientation;
    pose_pub_->publish(pose_msg);
  }

  // --- Static C callbacks bridged to CEVA SH-2 ---

  static void onAsyncEvent(void *cookie, sh2_AsyncEvent_t *event) {
    auto *node = static_cast<Bno085ImuNode *>(cookie);
    if (node != nullptr && event != nullptr && event->eventId == SH2_RESET) {
      node->reset_requested_ = true;
    }
  }

  static void onSensorEvent(void *cookie, sh2_SensorEvent_t *event) {
    auto *node = static_cast<Bno085ImuNode *>(cookie);
    if (node != nullptr && event != nullptr) {
      node->handleSensorEvent(event);
    }
  }

  static uint32_t halGetTimeUs(sh2_Hal_t *self) {
    auto *ctx = reinterpret_cast<HalContext *>(self);
    const auto dt = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - ctx->t0);
    return static_cast<uint32_t>(dt.count());
  }

  static int halOpen(sh2_Hal_t *self) {
    auto *ctx = reinterpret_cast<HalContext *>(self);
    ctx->t0 = std::chrono::steady_clock::now();

    ctx->fd = ::open(ctx->owner->i2c_device_.c_str(), O_RDWR);
    if (ctx->fd < 0) {
      return SH2_ERR_IO;
    }
    if (::ioctl(ctx->fd, I2C_SLAVE, ctx->owner->i2c_address_) < 0) {
      ::close(ctx->fd);
      ctx->fd = -1;
      return SH2_ERR_IO;
    }

    // SHTP software reset (channel 1 = Executable, command 1 = Reset)
    constexpr uint8_t kSoftReset[5] = {5, 0, 1, 0, 1};
    for (int attempt = 0; attempt < 5; ++attempt) {
      if (::write(ctx->fd, kSoftReset, sizeof(kSoftReset)) == sizeof(kSoftReset)) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(30));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    return SH2_OK;
  }

  static void halClose(sh2_Hal_t *self) {
    auto *ctx = reinterpret_cast<HalContext *>(self);
    if (ctx->fd >= 0) {
      ::close(ctx->fd);
      ctx->fd = -1;
    }
  }

  static int halRead(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len, uint32_t *t_us) {
    auto *ctx = reinterpret_cast<HalContext *>(self);
    if (ctx->fd < 0) {
      return 0;
    }

    uint8_t header[4] = {0, 0, 0, 0};
    if (::read(ctx->fd, header, sizeof(header)) != sizeof(header)) {
      return 0;
    }

    uint16_t packet_size =
        static_cast<uint16_t>(header[0]) | (static_cast<uint16_t>(header[1]) << 8);
    packet_size &= static_cast<uint16_t>(~0x8000U);

    if (packet_size == 0 || packet_size == 0x7FFF || packet_size > len) {
      return 0;
    }

    if (packet_size <= sizeof(header)) {
      std::memcpy(pBuffer, header, packet_size);
    } else {
      if (::read(ctx->fd, pBuffer, packet_size) != static_cast<ssize_t>(packet_size)) {
        return 0;
      }
    }

    *t_us = halGetTimeUs(self);
    return static_cast<int>(packet_size);
  }

  static int halWrite(sh2_Hal_t *self, uint8_t *pBuffer, unsigned len) {
    auto *ctx = reinterpret_cast<HalContext *>(self);
    if (ctx->fd < 0) {
      return 0;
    }
    const ssize_t written = ::write(ctx->fd, pBuffer, len);
    return (written < 0) ? 0 : static_cast<int>(written);
  }

  // Parameters
  std::string i2c_device_;
  uint8_t i2c_address_ = 0x4A;
  std::string frame_id_;
  double rate_hz_ = 50.0;
  bool use_magnetometer_ = false;
  bool use_linear_acceleration_ = true;

  // Sensor state
  HalContext hal_ctx_{};
  bool sh2_opened_ = false;
  bool reset_requested_ = false;

  bool has_gyro_ = false;
  bool has_accel_ = false;
  double gx_ = 0.0, gy_ = 0.0, gz_ = 0.0;
  double ax_ = 0.0, ay_ = 0.0, az_ = 0.0;

  // ROS 2 interfaces
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::TimerBase::SharedPtr service_timer_;
};

}  // namespace rc_autonomy

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<rc_autonomy::Bno085ImuNode>();
    rclcpp::spin(node);
  } catch (const std::exception &ex) {
    RCLCPP_FATAL(rclcpp::get_logger("bno085_imu_node"), "Fatal error: %s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

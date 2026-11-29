// Copyright 2026 Remigiusz Lesny
// Lightweight C++17 CSV telemetry logger (20 Hz) for comparing navigation paradigms:
// P1 (Nav2 Grid A*), P2 (Custom B-Spline C^2 + RPP), and P3 (Custom Hybrid A* + Reverse RPP).
// Logs intuitive physical metrics including min LiDAR clearance, E-Stop flag, and planning latency.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <memory>
#include <sstream>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace rc_autonomy {

class NavBenchmarkLogger : public rclcpp::Node {
public:
  NavBenchmarkLogger()
      : Node("nav_benchmark_logger"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    variant_ = this->declare_parameter<std::string>("variant", "custom_bspline");
    output_dir_ = this->declare_parameter<std::string>("output_dir", "/home/rem/dev/ros2_ws/logs");
    ref_path_topic_ = this->declare_parameter<std::string>("ref_path_topic", "/plan");
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/ldlidar_node/scan");
    rate_hz_ = this->declare_parameter<double>("rate_hz", 20.0);
    wheelbase_m_ = this->declare_parameter<double>("wheelbase_m", 0.26);
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");

    std::filesystem::create_directories(output_dir_);

    const auto now_sys = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm tm_buf{};
    localtime_r(&now_sys, &tm_buf);
    std::ostringstream fname;
    fname << output_dir_ << "/" << variant_ << "_"
          << std::put_time(&tm_buf, "%Y%m%d_%H%M%S") << ".csv";
    csv_path_ = fname.str();

    csv_file_.open(csv_path_, std::ios::out | std::ios::trunc);
    if (!csv_file_.is_open()) {
      throw std::runtime_error("Cannot open CSV log file: " + csv_path_);
    }

    csv_file_ << "timestamp_s,variant,x,y,yaw,cte_m,curvature,cmd_v,cmd_delta,"
              << "loop_ms,cpu_pct,temp_c,min_lidar_m,estop,plan_ms\n";
    csv_file_.flush();

    start_time_ = this->now();
    readProcStat(prev_total_jiffies_, prev_idle_jiffies_);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odometry/filtered", rclcpp::QoS(10),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { latest_odom_ = msg; });

    cmd_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
          latest_cmd_ = *msg;
          has_cmd_ = true;
        });

    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        "/goal_pose", rclcpp::QoS(10),
        [this](const geometry_msgs::msg::PoseStamped::SharedPtr) {
          last_goal_wall_ = std::chrono::steady_clock::now();
          waiting_for_plan_ = true;
        });

    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        ref_path_topic_, rclcpp::QoS(10),
        [this](const nav_msgs::msg::Path::SharedPtr msg) {
          latest_path_ = msg;
          if (waiting_for_plan_ && !has_explicit_plan_ms_) {
            last_plan_ms_ = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - last_goal_wall_).count();
            waiting_for_plan_ = false;
          }
        });

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::LaserScan::SharedPtr msg) {
          double min_r = std::numeric_limits<double>::infinity();
          for (float r : msg->ranges) {
            if (std::isfinite(r) && r >= msg->range_min && r <= msg->range_max) {
              if (static_cast<double>(r) < min_r) min_r = static_cast<double>(r);
            }
          }
          if (std::isfinite(min_r)) {
            latest_min_lidar_m_ = min_r;
          }
        });

    estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/estop", rclcpp::QoS(10),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          estop_active_ = msg->data;
        });

    hybrid_plan_ms_sub_ = this->create_subscription<std_msgs::msg::Float64>(
        "/hybrid_planner/plan_time_ms", rclcpp::QoS(10),
        [this](const std_msgs::msg::Float64::SharedPtr msg) {
          last_plan_ms_ = msg->data;
          has_explicit_plan_ms_ = true;
          waiting_for_plan_ = false;
        });

    bspline_metrics_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
        "/bspline/metrics", rclcpp::QoS(10),
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          // [kmax_raw, kmax_smooth, reduction_pct, s_used, compute_ms]
          if (msg->data.size() >= 5) {
            last_plan_ms_ = msg->data[4];
            has_explicit_plan_ms_ = true;
            waiting_for_plan_ = false;
          }
        });

    pp_dbg_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
        "/pure_pursuit/debug", rclcpp::QoS(10),
        [this](const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
          if (msg->data.size() >= 5) {
            pp_curvature_ = msg->data[1];
            pp_loop_ms_ = msg->data[4];
            has_pp_dbg_ = true;
          }
        });

    const auto period_ms = std::chrono::milliseconds(
        static_cast<int>(std::lround(1000.0 / std::clamp(rate_hz_, 5.0, 50.0))));
    log_timer_ = this->create_wall_timer(
        period_ms, std::bind(&NavBenchmarkLogger::logSample, this));

    RCLCPP_INFO(get_logger(), "nav_benchmark_logger recording [%s] -> %s",
                variant_.c_str(), csv_path_.c_str());
  }

  ~NavBenchmarkLogger() override {
    if (csv_file_.is_open()) {
      csv_file_.flush();
      csv_file_.close();
    }
  }

private:
  static double quatToYaw(double x, double y, double z, double w) {
    return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  }

  static bool readProcStat(uint64_t &total, uint64_t &idle) {
    std::ifstream f("/proc/stat");
    std::string cpu;
    uint64_t user = 0, nice = 0, sys = 0, id = 0, iowait = 0, irq = 0, softirq = 0, steal = 0;
    if (!(f >> cpu >> user >> nice >> sys >> id >> iowait >> irq >> softirq >> steal)) {
      return false;
    }
    idle = id + iowait;
    total = user + nice + sys + id + iowait + irq + softirq + steal;
    return true;
  }

  double readCpuPercent() {
    uint64_t total = 0, idle = 0;
    if (!readProcStat(total, idle)) {
      return 0.0;
    }
    const uint64_t d_total = total - prev_total_jiffies_;
    const uint64_t d_idle = idle - prev_idle_jiffies_;
    prev_total_jiffies_ = total;
    prev_idle_jiffies_ = idle;
    if (d_total == 0) {
      return last_cpu_pct_;
    }
    last_cpu_pct_ = 100.0 * static_cast<double>(d_total - d_idle) / static_cast<double>(d_total);
    return last_cpu_pct_;
  }

  static double readSocTempC() {
    std::ifstream f("/sys/class/thermal/thermal_zone0/temp");
    double millic = 0.0;
    if (f >> millic) {
      return millic / 1000.0;
    }
    return 0.0;
  }

  double computeCte(double rx, double ry) const {
    if (!latest_path_ || latest_path_->poses.empty()) {
      return 0.0;
    }
    double min_d2 = std::numeric_limits<double>::max();
    for (const auto &ps : latest_path_->poses) {
      const double dx = ps.pose.position.x - rx;
      const double dy = ps.pose.position.y - ry;
      min_d2 = std::min(min_d2, dx * dx + dy * dy);
    }
    return std::sqrt(min_d2);
  }

  void logSample() {
    const auto t_start = std::chrono::steady_clock::now();
    const double t_s = (this->now() - start_time_).seconds();

    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    bool have_pose = false;

    const std::string ref_frame =
        (latest_path_ && !latest_path_->header.frame_id.empty())
            ? latest_path_->header.frame_id
            : "map";
    try {
      const auto tf = tf_buffer_.lookupTransform(ref_frame, base_frame_, tf2::TimePointZero);
      rx = tf.transform.translation.x;
      ry = tf.transform.translation.y;
      ryaw = quatToYaw(
          tf.transform.rotation.x, tf.transform.rotation.y,
          tf.transform.rotation.z, tf.transform.rotation.w);
      have_pose = true;
    } catch (const tf2::TransformException &) {
    }
    if (!have_pose && latest_odom_) {
      rx = latest_odom_->pose.pose.position.x;
      ry = latest_odom_->pose.pose.position.y;
      ryaw = quatToYaw(
          latest_odom_->pose.pose.orientation.x, latest_odom_->pose.pose.orientation.y,
          latest_odom_->pose.pose.orientation.z, latest_odom_->pose.pose.orientation.w);
      have_pose = true;
    }
    if (!have_pose) {
      return;
    }

    const double cte = computeCte(rx, ry);
    const double cmd_v = has_cmd_ ? latest_cmd_.linear.x : 0.0;
    const double cmd_w = has_cmd_ ? latest_cmd_.angular.z : 0.0;
    const double cmd_delta = (std::abs(cmd_v) > 0.05)
        ? std::clamp(std::atan((cmd_w * wheelbase_m_) / cmd_v), -0.50, 0.50)
        : 0.0;
    const double curvature = has_pp_dbg_
        ? pp_curvature_
        : ((std::abs(cmd_v) > 0.05) ? (cmd_w / cmd_v) : 0.0);

    const double cpu_pct = readCpuPercent();
    const double temp_c = readSocTempC();
    const double loop_ms = has_pp_dbg_
        ? pp_loop_ms_
        : std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - t_start).count();

    csv_file_ << std::fixed << std::setprecision(4)
              << t_s << ',' << variant_ << ','
              << rx << ',' << ry << ',' << ryaw << ','
              << cte << ',' << curvature << ','
              << cmd_v << ',' << cmd_delta << ','
              << loop_ms << ',' << std::setprecision(2)
              << cpu_pct << ',' << temp_c << ','
              << std::setprecision(4) << latest_min_lidar_m_ << ','
              << (estop_active_ ? 1 : 0) << ','
              << std::setprecision(3) << last_plan_ms_ << '\n';

    if (++row_count_ % 20 == 0) {
      csv_file_.flush();
    }
  }

  std::string variant_;
  std::string output_dir_;
  std::string ref_path_topic_;
  std::string scan_topic_;
  std::string base_frame_;
  std::string csv_path_;
  double rate_hz_ = 20.0;
  double wheelbase_m_ = 0.26;

  std::ofstream csv_file_;
  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME};
  uint64_t prev_total_jiffies_ = 0;
  uint64_t prev_idle_jiffies_ = 0;
  double last_cpu_pct_ = 0.0;
  uint64_t row_count_ = 0;

  bool has_cmd_ = false;
  bool has_pp_dbg_ = false;
  double pp_curvature_ = 0.0;
  double pp_loop_ms_ = 0.0;
  double latest_min_lidar_m_ = 9.99;
  bool estop_active_ = false;

  std::chrono::steady_clock::time_point last_goal_wall_{};
  bool waiting_for_plan_ = false;
  bool has_explicit_plan_ms_ = false;
  double last_plan_ms_ = 0.0;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  nav_msgs::msg::Odometry::SharedPtr latest_odom_;
  nav_msgs::msg::Path::SharedPtr latest_path_;
  geometry_msgs::msg::Twist latest_cmd_{};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr hybrid_plan_ms_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr bspline_metrics_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr pp_dbg_sub_;
  rclcpp::TimerBase::SharedPtr log_timer_;
};

}  // namespace rc_autonomy

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<rc_autonomy::NavBenchmarkLogger>());
  } catch (const std::exception &ex) {
    RCLCPP_FATAL(rclcpp::get_logger("nav_benchmark_logger"), "%s", ex.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}

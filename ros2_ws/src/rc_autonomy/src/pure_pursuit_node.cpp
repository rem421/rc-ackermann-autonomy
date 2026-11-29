// Copyright 2026 Remigiusz Lesny
// Custom C++17 Regulated Pure Pursuit controller for 1:10 Ackermann RC car
// with adaptive curvature speed modulation, optional bidirectional gear-segment
// tracking (forward + reverse cusps for Hybrid A*), and directional 2D LiDAR E-Stop.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace rc_autonomy {

class PurePursuitNode : public rclcpp::Node {
public:
  PurePursuitNode()
      : Node("pure_pursuit_node"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    path_topic_ = this->declare_parameter<std::string>("path_topic", "/smoothed_plan");
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/ldlidar_node/scan");
    odom_topic_ = this->declare_parameter<std::string>("odom_topic", "/odometry/filtered");
    cmd_topic_ = this->declare_parameter<std::string>("cmd_topic", "/cmd_vel_nav");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");

    rate_hz_ = this->declare_parameter<double>("rate_hz", 20.0);
    wheelbase_m_ = this->declare_parameter<double>("wheelbase_m", 0.26);
    lookahead_dist_m_ = this->declare_parameter<double>("lookahead_dist_m", 0.48);
    lookahead_vel_gain_ = this->declare_parameter<double>("lookahead_vel_gain", 0.45);
    lookahead_max_m_ = this->declare_parameter<double>("lookahead_max_m", 0.80);
    max_steer_rad_ = this->declare_parameter<double>("max_steer_rad", 0.50);
    max_steer_rate_rad_s_ = this->declare_parameter<double>("max_steer_rate_rad_s", 2.00);
    steer_ema_alpha_ = this->declare_parameter<double>("steer_ema_alpha", 0.65);
    yaw_damping_gain_ = this->declare_parameter<double>("yaw_damping_gain", 0.22);
    max_accel_mps2_ = this->declare_parameter<double>("max_accel_mps2", 1.4);
    v_min_mps_ = this->declare_parameter<double>("v_min_mps", 0.25);
    v_max_mps_ = this->declare_parameter<double>("v_max_mps", 0.65);
    v_reverse_mps_ = this->declare_parameter<double>("v_reverse_mps", 0.35);
    goal_tolerance_m_ = this->declare_parameter<double>("goal_tolerance_m", 0.22);
    cusp_tolerance_m_ = this->declare_parameter<double>("cusp_tolerance_m", 0.10);
    allow_reversing_ = this->declare_parameter<bool>("allow_reversing", false);

    // Directional LiDAR E-Stop cone parameters (+/-20 deg in direction of travel)
    estop_half_angle_rad_ = this->declare_parameter<double>("estop_half_angle_deg", 20.0) * M_PI / 180.0;
    estop_distance_m_ = this->declare_parameter<double>("estop_distance_m", 0.28);
    estop_min_beams_ = this->declare_parameter<int>("estop_min_beams", 4);
    enable_lidar_estop_ = this->declare_parameter<bool>("enable_lidar_estop", true);

    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        path_topic_, rclcpp::QoS(10),
        [this](const nav_msgs::msg::Path::SharedPtr msg) {
          active_path_ = msg;
          goal_reached_ = false;
          buildGearSegments(*msg);
          RCLCPP_INFO(
              get_logger(),
              "Received new trajectory (%zu waypoints, %zu gear segment(s), frame='%s')",
              msg->poses.size(), segments_.size(), msg->header.frame_id.c_str());
        });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, rclcpp::QoS(10),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          latest_odom_ = msg;
        });

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
        scan_topic_, rclcpp::SensorDataQoS(),
        std::bind(&PurePursuitNode::onScan, this, std::placeholders::_1));

    reset_estop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
        "/reset_estop", rclcpp::QoS(10),
        [this](const std_msgs::msg::Bool::SharedPtr msg) {
          if (msg->data && lidar_estop_latched_) {
            lidar_estop_latched_ = false;
            std_msgs::msg::Bool release;
            release.data = false;
            estop_pub_->publish(release);
            RCLCPP_WARN(get_logger(), "LiDAR E-Stop reset by operator.");
          }
        });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(cmd_topic_, rclcpp::QoS(10));
    estop_pub_ = this->create_publisher<std_msgs::msg::Bool>("/estop", rclcpp::QoS(10));
    lookahead_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>(
        "/pure_pursuit/lookahead_point", rclcpp::QoS(10));
    debug_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/pure_pursuit/debug", rclcpp::QoS(10));

    const auto period_ms = std::chrono::milliseconds(
        static_cast<int>(std::lround(1000.0 / std::clamp(rate_hz_, 5.0, 50.0))));
    control_timer_ = this->create_wall_timer(
        period_ms, std::bind(&PurePursuitNode::controlLoop, this));

    RCLCPP_INFO(
        get_logger(),
        "pure_pursuit_node ready at %.1f Hz (Ld=%.2fm, v=[%.2f..%.2f]m/s, rev=%s, E-Stop<%.2fm)",
        rate_hz_, lookahead_dist_m_, v_min_mps_, v_max_mps_,
        allow_reversing_ ? "ON" : "OFF", estop_distance_m_);
  }

private:
  struct GearSegment {
    size_t start_idx = 0;
    size_t end_idx = 0; // inclusive
    int dir = 1;        // +1 forward, -1 reverse
  };

  static double quatToYaw(double x, double y, double z, double w) {
    return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  }

  static double wrapAngle(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
  }

  void buildGearSegments(const nav_msgs::msg::Path &path) {
    segments_.clear();
    active_seg_idx_ = 0;
    shift_pause_ticks_ = 0;
    if (path.poses.size() < 2) {
      current_dir_ = 1;
      return;
    }

    if (!allow_reversing_) {
      segments_.push_back({0, path.poses.size() - 1, 1});
      current_dir_ = 1;
      return;
    }

    auto poseDir = [](const geometry_msgs::msg::PoseStamped &ps) {
      return (ps.pose.position.z < -0.005) ? -1 : 1;
    };

    size_t seg_start = 0;
    int seg_dir = poseDir(path.poses[0]);
    for (size_t i = 1; i < path.poses.size(); ++i) {
      const int d = poseDir(path.poses[i]);
      if (d != seg_dir) {
        segments_.push_back({seg_start, i - 1, seg_dir});
        seg_start = i;
        seg_dir = d;
      }
    }
    segments_.push_back({seg_start, path.poses.size() - 1, seg_dir});
    current_dir_ = segments_[0].dir;
  }

  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
    if (!enable_lidar_estop_ || lidar_estop_latched_) {
      return;
    }
    // Only guard when actively following a path
    if (!active_path_ || goal_reached_) {
      return;
    }

    // Check front cone (0 rad) when moving forward, rear cone (pi rad) when reversing
    const double center_angle = (current_dir_ >= 0) ? 0.0 : M_PI;
    // Rear overhang is slightly shorter than front bumper
    const double guard_dist = (current_dir_ >= 0)
        ? estop_distance_m_
        : std::max(0.18, estop_distance_m_ - 0.06);

    int consecutive_hits = 0;
    for (size_t i = 0; i < msg->ranges.size(); ++i) {
      const double angle = wrapAngle(
          static_cast<double>(msg->angle_min) +
          static_cast<double>(i) * static_cast<double>(msg->angle_increment));
      const double rel = wrapAngle(angle - center_angle);
      if (std::abs(rel) > estop_half_angle_rad_) {
        consecutive_hits = 0;
        continue;
      }
      const float r = msg->ranges[i];
      if (std::isfinite(r) && r >= msg->range_min && r <= guard_dist) {
        if (++consecutive_hits >= estop_min_beams_) {
          lidar_estop_latched_ = true;
          std_msgs::msg::Bool estop_msg;
          estop_msg.data = true;
          estop_pub_->publish(estop_msg);
          RCLCPP_ERROR(
              get_logger(),
              "LIDAR E-STOP TRIGGERED (%s cone)! %d beams < %.2f m.",
              (current_dir_ >= 0) ? "FRONT" : "REAR", consecutive_hits, guard_dist);
          return;
        }
      } else {
        consecutive_hits = 0;
      }
    }
  }

  bool getRobotPose(const std::string &target_frame, double &rx, double &ry, double &ryaw) {
    if (!target_frame.empty()) {
      try {
        const auto tf = tf_buffer_.lookupTransform(target_frame, base_frame_, tf2::TimePointZero);
        rx = tf.transform.translation.x;
        ry = tf.transform.translation.y;
        ryaw = quatToYaw(
            tf.transform.rotation.x, tf.transform.rotation.y,
            tf.transform.rotation.z, tf.transform.rotation.w);
        return true;
      } catch (const tf2::TransformException &) {
      }
    }
    if (latest_odom_) {
      rx = latest_odom_->pose.pose.position.x;
      ry = latest_odom_->pose.pose.position.y;
      ryaw = quatToYaw(
          latest_odom_->pose.pose.orientation.x, latest_odom_->pose.pose.orientation.y,
          latest_odom_->pose.pose.orientation.z, latest_odom_->pose.pose.orientation.w);
      return true;
    }
    return false;
  }

  void controlLoop() {
    const auto t_start = std::chrono::steady_clock::now();

    if (!active_path_ || active_path_->poses.size() < 2 || segments_.empty() || goal_reached_) {
      return;
    }

    geometry_msgs::msg::Twist cmd{};
    double cte_m = 0.0;
    double kappa = 0.0;
    double v_target = 0.0;
    double delta = 0.0;

    if (lidar_estop_latched_) {
      prev_delta_ = 0.0;
      prev_v_ = 0.0;
      cmd_pub_->publish(cmd);
      publishDebug(cte_m, kappa, 0.0, 0.0, t_start);
      return;
    }

    if (shift_pause_ticks_ > 0) {
      --shift_pause_ticks_;
      prev_delta_ = 0.0;
      prev_v_ = 0.0;
      cmd_pub_->publish(cmd);
      publishDebug(cte_m, kappa, 0.0, 0.0, t_start);
      return;
    }

    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    if (!getRobotPose(active_path_->header.frame_id, rx, ry, ryaw)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *this->get_clock(), 3000,
                           "Waiting for robot pose (TF %s->%s or %s)...",
                           active_path_->header.frame_id.c_str(), base_frame_.c_str(),
                           odom_topic_.c_str());
      return;
    }

    const auto &poses = active_path_->poses;

    // Advance gear segment only once we genuinely reach the gear-change cusp
    while (active_seg_idx_ + 1 < segments_.size()) {
      const auto &seg = segments_[active_seg_idx_];
      const auto &seg_end_p = poses[seg.end_idx].pose.position;
      const double dist_cusp = std::hypot(seg_end_p.x - rx, seg_end_p.y - ry);
      // Also check longitudinal projection of cusp along current gear direction
      const double cdx = seg_end_p.x - rx;
      const double cdy = seg_end_p.y - ry;
      const double cusp_along = (seg.dir >= 0)
          ? (std::cos(ryaw) * cdx + std::sin(ryaw) * cdy)
          : -(std::cos(ryaw) * cdx + std::sin(ryaw) * cdy);
      if (dist_cusp <= cusp_tolerance_m_ || (dist_cusp <= 0.22 && cusp_along <= 0.02)) {
        ++active_seg_idx_;
        current_dir_ = segments_[active_seg_idx_].dir;
        shift_pause_ticks_ = 10; // 0.50 s full stop before reversing gear direction
        RCLCPP_INFO(get_logger(), "Gear cusp reached (d=%.2fm) -> shifting to %s (segment %zu/%zu)",
                    dist_cusp, (current_dir_ >= 0) ? "FORWARD" : "REVERSE",
                    active_seg_idx_ + 1, segments_.size());
        cmd_pub_->publish(cmd);
        publishDebug(0.0, 0.0, 0.0, 0.0, t_start);
        return;
      }
      break;
    }

    const auto &seg = segments_[active_seg_idx_];
    current_dir_ = seg.dir;

    // Final goal check (only on final segment so cusps do not trigger false stop)
    if (active_seg_idx_ + 1 == segments_.size()) {
      const auto &goal_p = poses[seg.end_idx].pose.position;
      const double dist_to_goal = std::hypot(goal_p.x - rx, goal_p.y - ry);
      if (dist_to_goal <= goal_tolerance_m_) {
        goal_reached_ = true;
        prev_delta_ = 0.0;
        prev_v_ = 0.0;
        cmd_pub_->publish(cmd);
        RCLCPP_INFO(get_logger(), "Goal reached (dist=%.3f m). Stopping cleanly.", dist_to_goal);
        publishDebug(0.0, 0.0, 0.0, 0.0, t_start);
        return;
      }
    }

    // 1. Find closest waypoint within active gear segment
    size_t closest_idx = seg.start_idx;
    double min_dist_sq = std::numeric_limits<double>::max();
    for (size_t i = seg.start_idx; i <= seg.end_idx; ++i) {
      const double dx = poses[i].pose.position.x - rx;
      const double dy = poses[i].pose.position.y - ry;
      const double d2 = dx * dx + dy * dy;
      if (d2 < min_dist_sq) {
        min_dist_sq = d2;
        closest_idx = i;
      }
    }
    cte_m = std::sqrt(min_dist_sq);

    // 2. Search forward in active gear segment for velocity-adaptive lookahead point >= Ld(v)
    //    with linear sub-segment interpolation to eliminate waypoint quantization jitter.
    const double eff_ld_target = (current_dir_ >= 0)
        ? std::clamp(lookahead_dist_m_ + lookahead_vel_gain_ * std::abs(prev_v_),
                     lookahead_dist_m_, lookahead_max_m_)
        : std::min(lookahead_dist_m_, 0.42);
    size_t la_idx = seg.end_idx;
    for (size_t i = closest_idx; i <= seg.end_idx; ++i) {
      const double d = std::hypot(poses[i].pose.position.x - rx, poses[i].pose.position.y - ry);
      if (d >= eff_ld_target) {
        la_idx = i;
        break;
      }
    }

    double lx_w = poses[la_idx].pose.position.x;
    double ly_w = poses[la_idx].pose.position.y;
    if (la_idx > seg.start_idx && la_idx > closest_idx) {
      const double x0 = poses[la_idx - 1].pose.position.x;
      const double y0 = poses[la_idx - 1].pose.position.y;
      const double d0 = std::hypot(x0 - rx, y0 - ry);
      const double d1 = std::hypot(lx_w - rx, ly_w - ry);
      if (d1 > d0 + 1e-6 && d0 < eff_ld_target && d1 >= eff_ld_target) {
        const double t = std::clamp((eff_ld_target - d0) / (d1 - d0), 0.0, 1.0);
        lx_w = x0 + t * (lx_w - x0);
        ly_w = y0 + t * (ly_w - y0);
      }
    }

    // 3. Transform lookahead point to robot local frame (base_footprint)
    const double dx = lx_w - rx;
    const double dy = ly_w - ry;
    const double c = std::cos(ryaw);
    const double s = std::sin(ryaw);
    const double x_local = c * dx + s * dy;
    const double y_local = -s * dx + c * dy;

    const double ld_eff = std::max(0.15, std::hypot(x_local, y_local));
    kappa = (2.0 * y_local) / (ld_eff * ld_eff);

    // Signed longitudinal projection along direction of travel
    const double x_along = (current_dir_ >= 0) ? x_local : -x_local;
    double raw_delta = 0.0;
    if (x_along < 0.0) {
      raw_delta = (y_local >= 0.0) ? max_steer_rad_ : -max_steer_rad_;
    } else {
      raw_delta = std::clamp(std::atan(kappa * wheelbase_m_), -max_steer_rad_, max_steer_rad_);
      // Gyroscopic yaw-rate damping (derivative term D) for forward driving:
      // full damping on straights/exits to critically damp lateral oscillations,
      // gently tapered during tight full-lock turns to preserve cornering agility.
      if (current_dir_ >= 0 && latest_odom_ && yaw_damping_gain_ > 0.0) {
        const double wz = latest_odom_->twist.twist.angular.z;
        const double straight_weight = std::max(0.25, 1.0 - std::abs(raw_delta) / max_steer_rad_);
        const double damp = std::clamp(-yaw_damping_gain_ * straight_weight * wz, -0.20, 0.20);
        raw_delta = std::clamp(raw_delta + damp, -max_steer_rad_, max_steer_rad_);
      }
    }

    // 3b. Smooth steering: EMA low-pass + physical slew-rate limiter (eliminates servo jerks)
    const double dt = 1.0 / std::clamp(rate_hz_, 5.0, 50.0);
    const double ema_alpha = (current_dir_ >= 0) ? steer_ema_alpha_ : 0.65;
    const double max_rate = (current_dir_ >= 0) ? max_steer_rate_rad_s_ : 2.8;
    const double filtered_delta = ema_alpha * raw_delta + (1.0 - ema_alpha) * prev_delta_;
    const double max_step = max_rate * dt;
    delta = std::clamp(filtered_delta, prev_delta_ - max_step, prev_delta_ + max_step);
    delta = std::clamp(delta, -max_steer_rad_, max_steer_rad_);
    prev_delta_ = delta;

    // 4. Physics-based lateral-acceleration speed limit (v^2 * |kappa| <= a_y_max):
    //    maintains V_max on straights/gentle kinks and smoothly brakes into every corner apex.
    double desired_v = 0.0;
    if (current_dir_ >= 0) {
      const double abs_kappa = std::abs(std::tan(delta) / wheelbase_m_);
      constexpr double kMaxLatAccel = 0.46;  // m/s^2 (centripetal grip limit for 1:10 indoor RC)
      if (abs_kappa > 1e-4) {
        desired_v = std::clamp(std::sqrt(kMaxLatAccel / abs_kappa), v_min_mps_, v_max_mps_);
      } else {
        desired_v = v_max_mps_;
      }
    } else {
      const double v_rev_mag = v_reverse_mps_ - (std::abs(delta) / max_steer_rad_) * (v_reverse_mps_ - 0.22);
      desired_v = -std::clamp(v_rev_mag, 0.22, v_reverse_mps_);
    }
    const double max_dv = max_accel_mps2_ * dt;
    v_target = std::clamp(desired_v, prev_v_ - max_dv, prev_v_ + max_dv);
    prev_v_ = v_target;

    // Exact Ackermann bicycle conversion: works identically for both v > 0 and v < 0!
    cmd.linear.x = v_target;
    cmd.angular.z = v_target * std::tan(delta) / wheelbase_m_;
    cmd_pub_->publish(cmd);

    geometry_msgs::msg::PointStamped la_msg;
    la_msg.header.stamp = this->now();
    la_msg.header.frame_id = active_path_->header.frame_id;
    la_msg.point.x = lx_w;
    la_msg.point.y = ly_w;
    la_msg.point.z = 0.05;
    lookahead_pub_->publish(la_msg);

    publishDebug(cte_m, kappa, v_target, delta, t_start);
  }

  void publishDebug(
      double cte, double kappa, double v, double delta,
      const std::chrono::steady_clock::time_point &t_start) {
    const double loop_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t_start).count();
    std_msgs::msg::Float64MultiArray dbg;
    dbg.data = {cte, kappa, v, delta, loop_ms, lidar_estop_latched_ ? 1.0 : 0.0};
    debug_pub_->publish(dbg);
  }

  std::string path_topic_;
  std::string scan_topic_;
  std::string odom_topic_;
  std::string cmd_topic_;
  std::string base_frame_;

  double rate_hz_ = 20.0;
  double wheelbase_m_ = 0.26;
  double lookahead_dist_m_ = 0.48;
  double lookahead_vel_gain_ = 0.45;
  double lookahead_max_m_ = 0.80;
  double max_steer_rad_ = 0.50;
  double max_steer_rate_rad_s_ = 2.00;
  double steer_ema_alpha_ = 0.65;
  double yaw_damping_gain_ = 0.22;
  double max_accel_mps2_ = 1.4;
  double v_min_mps_ = 0.25;
  double v_max_mps_ = 0.65;
  double v_reverse_mps_ = 0.35;
  double goal_tolerance_m_ = 0.22;
  double cusp_tolerance_m_ = 0.10;
  bool allow_reversing_ = false;

  double estop_half_angle_rad_ = 20.0 * M_PI / 180.0;
  double estop_distance_m_ = 0.28;
  int estop_min_beams_ = 4;
  bool enable_lidar_estop_ = true;

  bool goal_reached_ = false;
  bool lidar_estop_latched_ = false;
  int current_dir_ = 1;
  size_t active_seg_idx_ = 0;
  int shift_pause_ticks_ = 0;
  double prev_delta_ = 0.0;
  double prev_v_ = 0.0;
  std::vector<GearSegment> segments_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  nav_msgs::msg::Path::SharedPtr active_path_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_estop_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr lookahead_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr debug_pub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
};

}  // namespace rc_autonomy

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_autonomy::PurePursuitNode>());
  rclcpp::shutdown();
  return 0;
}

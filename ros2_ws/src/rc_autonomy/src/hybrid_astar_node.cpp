// Copyright 2026 Remigiusz Lesny
// Custom C++17 3D (x, y, theta) Hybrid A* kinematic planner for 1:10 Ackermann RC car.
// Supports 6 forward/reverse motion primitives (R_min = L / tan(delta_max) ~= 0.48 m),
// 2D holonomic-with-obstacles Dijkstra heuristic on /global_costmap/costmap,
// 3-point vehicle footprint collision checking, and gear-encoded /hybrid_plan output
// (pose.position.z = +0.02 forward, -0.02 reverse).

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <queue>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

namespace rc_autonomy {

namespace {

constexpr double kTwoPi = 2.0 * M_PI;

inline double wrapAngle(double a) {
  while (a > M_PI) a -= kTwoPi;
  while (a <= -M_PI) a += kTwoPi;
  return a;
}

inline double quatToYaw(double x, double y, double z, double w) {
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}

struct Node3D {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  double g = 0.0;
  double h = 0.0;
  int dir = 1;       // +1 forward, -1 reverse
  int steer_idx = 1; // 0: right (-max), 1: straight (0), 2: left (+max)
  int parent = -1;
};

struct OpenItem {
  double f;
  int idx;
  bool operator>(const OpenItem &o) const { return f > o.f; }
};

struct Cell2D {
  double dist;
  int idx;
  bool operator>(const Cell2D &o) const { return dist > o.dist; }
};

}  // namespace

class HybridAStarNode : public rclcpp::Node {
public:
  HybridAStarNode()
      : Node("hybrid_astar_node"),
        tf_buffer_(this->get_clock()),
        tf_listener_(tf_buffer_) {
    costmap_topic_ = this->declare_parameter<std::string>("costmap_topic", "/global_costmap/costmap");
    goal_topic_ = this->declare_parameter<std::string>("goal_topic", "/goal_pose");
    output_plan_topic_ = this->declare_parameter<std::string>("output_plan_topic", "/hybrid_plan");
    base_frame_ = this->declare_parameter<std::string>("base_frame", "base_footprint");

    wheelbase_m_ = this->declare_parameter<double>("wheelbase_m", 0.26);
    max_steer_rad_ = this->declare_parameter<double>("max_steer_rad", 0.50);
    step_length_m_ = this->declare_parameter<double>("step_length_m", 0.24);
    sub_steps_ = this->declare_parameter<int>("sub_steps", 6);
    xy_resolution_m_ = this->declare_parameter<double>("xy_resolution_m", 0.08);
    yaw_bins_ = this->declare_parameter<int>("yaw_bins", 24);
    goal_tolerance_m_ = this->declare_parameter<double>("goal_tolerance_m", 0.32);

    obstacle_threshold_ = this->declare_parameter<int>("obstacle_threshold", 62);
    reverse_penalty_ = this->declare_parameter<double>("reverse_penalty", 1.6);
    switch_penalty_ = this->declare_parameter<double>("switch_penalty", 1.4);
    steer_penalty_ = this->declare_parameter<double>("steer_penalty", 0.08);
    cost_weight_ = this->declare_parameter<double>("cost_weight", 0.012);
    max_expansions_ = this->declare_parameter<int>("max_expansions", 35000);

    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        costmap_topic_, map_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
          latest_costmap_ = msg;
        });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odometry/filtered", rclcpp::QoS(10),
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          latest_odom_ = msg;
        });

    goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        goal_topic_, rclcpp::QoS(10),
        std::bind(&HybridAStarNode::onGoal, this, std::placeholders::_1));

    plan_pub_ = this->create_publisher<nav_msgs::msg::Path>(output_plan_topic_, rclcpp::QoS(10));
    plan_time_pub_ = this->create_publisher<std_msgs::msg::Float64>(
        "/hybrid_planner/plan_time_ms", rclcpp::QoS(10));

    RCLCPP_INFO(
        get_logger(),
        "hybrid_astar_node (C++17) ready: L=%.2fm, delta_max=%.2frad (R_min=%.2fm), "
        "xy=%.2fm, yaw_bins=%d, rev_pen=%.1f -> %s",
        wheelbase_m_, max_steer_rad_, wheelbase_m_ / std::tan(max_steer_rad_),
        xy_resolution_m_, yaw_bins_, reverse_penalty_, output_plan_topic_.c_str());
  }

private:
  bool getRobotPose(const std::string &target_frame, double &rx, double &ry, double &ryaw) {
    const std::string frame = target_frame.empty() ? "map" : target_frame;
    try {
      const auto tf = tf_buffer_.lookupTransform(frame, base_frame_, tf2::TimePointZero);
      rx = tf.transform.translation.x;
      ry = tf.transform.translation.y;
      ryaw = quatToYaw(
          tf.transform.rotation.x, tf.transform.rotation.y,
          tf.transform.rotation.z, tf.transform.rotation.w);
      return true;
    } catch (const tf2::TransformException &) {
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

  // Returns OccupancyGrid cell cost in [0..100], or 100 if out-of-bounds
  int getCellCost(const nav_msgs::msg::OccupancyGrid &grid, double wx, double wy) const {
    const int gx = static_cast<int>(std::floor((wx - grid.info.origin.position.x) / grid.info.resolution));
    const int gy = static_cast<int>(std::floor((wy - grid.info.origin.position.y) / grid.info.resolution));
    if (gx < 0 || gy < 0 ||
        gx >= static_cast<int>(grid.info.width) ||
        gy >= static_cast<int>(grid.info.height)) {
      return 100;
    }
    const int8_t val = grid.data[static_cast<size_t>(gy) * grid.info.width + static_cast<size_t>(gx)];
    if (val < 0) return 10; // unknown space slightly penalized, not lethal
    return static_cast<int>(val);
  }

  // 3-point footprint collision check along rear axle -> center -> front bumper
  bool isPoseValid(
      const nav_msgs::msg::OccupancyGrid &grid,
      double x, double y, double yaw, int &max_cost_out) const {
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    static constexpr std::array<double, 3> kOffsets = {-0.03, 0.13, 0.27};
    max_cost_out = 0;
    for (double off : kOffsets) {
      const int cost = getCellCost(grid, x + off * c, y + off * s);
      if (cost >= obstacle_threshold_) {
        return false;
      }
      if (cost > max_cost_out) {
        max_cost_out = cost;
      }
    }
    return true;
  }

  // Build 2D obstacle-aware Dijkstra distance field from (gx, gy) on a 2x downsampled grid
  struct Heuristic2D {
    int w = 0;
    int h = 0;
    double res = 0.06;
    double ox = 0.0;
    double oy = 0.0;
    std::vector<float> dist;

    double query(double wx, double wy, double gx, double gy) const {
      const double euclid = std::hypot(gx - wx, gy - wy);
      if (dist.empty()) return euclid;
      const int ix = static_cast<int>(std::floor((wx - ox) / res));
      const int iy = static_cast<int>(std::floor((wy - oy) / res));
      if (ix < 0 || iy < 0 || ix >= w || iy >= h) return euclid;
      const float d = dist[static_cast<size_t>(iy) * static_cast<size_t>(w) + static_cast<size_t>(ix)];
      if (!std::isfinite(d)) return euclid * 2.5 + 2.0;
      return std::max(static_cast<double>(d), euclid);
    }
  };

  Heuristic2D computeHeuristic2D(
      const nav_msgs::msg::OccupancyGrid &grid, double gx, double gy) const {
    Heuristic2D h2d;
    const int ds = 2; // 2x downsample (3 cm -> 6 cm) for ~1 ms Dijkstra
    h2d.w = std::max(1, static_cast<int>(grid.info.width) / ds);
    h2d.h = std::max(1, static_cast<int>(grid.info.height) / ds);
    h2d.res = grid.info.resolution * ds;
    h2d.ox = grid.info.origin.position.x;
    h2d.oy = grid.info.origin.position.y;

    const size_t total = static_cast<size_t>(h2d.w) * static_cast<size_t>(h2d.h);
    h2d.dist.assign(total, std::numeric_limits<float>::infinity());
    std::vector<uint8_t> blocked(total, 0);

    for (int y = 0; y < h2d.h; ++y) {
      for (int x = 0; x < h2d.w; ++x) {
        int max_c = 0;
        for (int dy = 0; dy < ds; ++dy) {
          for (int dx = 0; dx < ds; ++dx) {
            const int rx = x * ds + dx;
            const int ry = y * ds + dy;
            if (rx < static_cast<int>(grid.info.width) && ry < static_cast<int>(grid.info.height)) {
              const int8_t v = grid.data[static_cast<size_t>(ry) * grid.info.width + static_cast<size_t>(rx)];
              if (v > max_c) max_c = v;
            }
          }
        }
        if (max_c >= obstacle_threshold_) {
          blocked[static_cast<size_t>(y) * static_cast<size_t>(h2d.w) + static_cast<size_t>(x)] = 1;
        }
      }
    }

    int gix = std::clamp(static_cast<int>(std::floor((gx - h2d.ox) / h2d.res)), 0, h2d.w - 1);
    int giy = std::clamp(static_cast<int>(std::floor((gy - h2d.oy) / h2d.res)), 0, h2d.h - 1);
    const int start_idx = giy * h2d.w + gix;
    blocked[static_cast<size_t>(start_idx)] = 0; // ensure goal cell is seedable
    h2d.dist[static_cast<size_t>(start_idx)] = 0.0f;

    std::priority_queue<Cell2D, std::vector<Cell2D>, std::greater<Cell2D>> pq;
    pq.push({0.0, start_idx});

    static constexpr int kDx[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static constexpr int kDy[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    const double step_straight = h2d.res;
    const double step_diag = h2d.res * 1.41421356237;

    while (!pq.empty()) {
      const auto cur = pq.top();
      pq.pop();
      if (cur.dist > h2d.dist[static_cast<size_t>(cur.idx)] + 1e-5) continue;
      const int cx = cur.idx % h2d.w;
      const int cy = cur.idx / h2d.w;

      for (int k = 0; k < 8; ++k) {
        const int nx = cx + kDx[k];
        const int ny = cy + kDy[k];
        if (nx < 0 || ny < 0 || nx >= h2d.w || ny >= h2d.h) continue;
        const int nidx = ny * h2d.w + nx;
        if (blocked[static_cast<size_t>(nidx)]) continue;
        const double nd = cur.dist + ((k < 4) ? step_straight : step_diag);
        if (nd < h2d.dist[static_cast<size_t>(nidx)]) {
          h2d.dist[static_cast<size_t>(nidx)] = static_cast<float>(nd);
          pq.push({nd, nidx});
        }
      }
    }
    return h2d;
  }

  int64_t stateKey(double x, double y, double yaw, int dir) const {
    const int64_t ix = static_cast<int64_t>(std::floor(x / xy_resolution_m_)) + 100000;
    const int64_t iy = static_cast<int64_t>(std::floor(y / xy_resolution_m_)) + 100000;
    double norm_yaw = wrapAngle(yaw);
    if (norm_yaw < 0.0) norm_yaw += kTwoPi;
    int64_t it = static_cast<int64_t>(std::floor((norm_yaw / kTwoPi) * yaw_bins_)) % yaw_bins_;
    const int64_t idir = (dir >= 0) ? 1 : 0;
    return ((ix * 200003LL + iy) * 64LL + it) * 2LL + idir;
  }

  void onGoal(const geometry_msgs::msg::PoseStamped::SharedPtr goal_msg) {
    if (!latest_costmap_) {
      RCLCPP_WARN(get_logger(), "No /global_costmap/costmap received yet; cannot run Hybrid A*.");
      return;
    }

    const auto t0 = std::chrono::steady_clock::now();
    const auto &grid = *latest_costmap_;
    const std::string frame = grid.header.frame_id.empty() ? "map" : grid.header.frame_id;

    double sx = 0.0, sy = 0.0, syaw = 0.0;
    if (!getRobotPose(frame, sx, sy, syaw)) {
      RCLCPP_WARN(get_logger(), "Cannot get robot pose in frame '%s' for Hybrid A*.", frame.c_str());
      return;
    }

    const double gx = goal_msg->pose.position.x;
    const double gy = goal_msg->pose.position.y;

    // 1. Compute 2D obstacle-aware heuristic
    const auto h2d = computeHeuristic2D(grid, gx, gy);

    // 2. Initialize 3D Hybrid A* open set
    std::vector<Node3D> nodes;
    nodes.reserve(8192);

    Node3D start_node;
    start_node.x = sx;
    start_node.y = sy;
    start_node.yaw = wrapAngle(syaw);
    start_node.g = 0.0;
    start_node.h = h2d.query(sx, sy, gx, gy);
    start_node.dir = 1;
    start_node.steer_idx = 1;
    start_node.parent = -1;
    nodes.push_back(start_node);

    std::priority_queue<OpenItem, std::vector<OpenItem>, std::greater<OpenItem>> open;
    open.push({start_node.h, 0});

    std::unordered_map<int64_t, double> best_g;
    best_g.reserve(16384);
    best_g[stateKey(sx, sy, syaw, 1)] = 0.0;

    const std::array<double, 3> steers = {-max_steer_rad_, 0.0, max_steer_rad_};
    const std::array<int, 2> dirs = {1, -1};
    const double ds = step_length_m_ / static_cast<double>(sub_steps_);

    int goal_idx = -1;
    int best_fallback_idx = 0;
    double best_fallback_dist = std::hypot(gx - sx, gy - sy);
    int expansions = 0;

    while (!open.empty() && expansions < max_expansions_) {
      const auto top = open.top();
      open.pop();
      const int cur_idx = top.idx;
      const Node3D cur = nodes[static_cast<size_t>(cur_idx)];

      const double dist_to_goal = std::hypot(gx - cur.x, gy - cur.y);
      if (dist_to_goal < best_fallback_dist) {
        best_fallback_dist = dist_to_goal;
        best_fallback_idx = cur_idx;
      }
      if (dist_to_goal <= goal_tolerance_m_) {
        goal_idx = cur_idx;
        break;
      }

      const int64_t cur_key = stateKey(cur.x, cur.y, cur.yaw, cur.dir);
      auto it_best = best_g.find(cur_key);
      if (it_best != best_g.end() && cur.g > it_best->second + 1e-5) {
        continue;
      }
      ++expansions;

      for (int dir : dirs) {
        for (int s_idx = 0; s_idx < 3; ++s_idx) {
          const double delta = steers[static_cast<size_t>(s_idx)];
          const double tan_d = std::tan(delta);

          double nx = cur.x;
          double ny = cur.y;
          double nyaw = cur.yaw;
          bool valid = true;
          int arc_max_cost = 0;

          for (int step = 0; step < sub_steps_; ++step) {
            nx += static_cast<double>(dir) * ds * std::cos(nyaw);
            ny += static_cast<double>(dir) * ds * std::sin(nyaw);
            nyaw = wrapAngle(nyaw + static_cast<double>(dir) * (ds / wheelbase_m_) * tan_d);

            int c_step = 0;
            if (!isPoseValid(grid, nx, ny, nyaw, c_step)) {
              valid = false;
              break;
            }
            if (c_step > arc_max_cost) arc_max_cost = c_step;
          }

          if (!valid) continue;

          double step_cost = step_length_m_ * ((dir < 0) ? reverse_penalty_ : 1.0);
          if (cur.parent >= 0 && dir != cur.dir) {
            step_cost += switch_penalty_;
          }
          if (s_idx != 1) {
            step_cost += steer_penalty_ * step_length_m_;
          }
          if (cur.parent >= 0 && s_idx != cur.steer_idx) {
            step_cost += 0.06 * static_cast<double>(std::abs(s_idx - cur.steer_idx));
          }
          step_cost += cost_weight_ * static_cast<double>(arc_max_cost) * step_length_m_;

          const double ng = cur.g + step_cost;
          const int64_t nkey = stateKey(nx, ny, nyaw, dir);
          auto it = best_g.find(nkey);
          if (it != best_g.end() && ng >= it->second - 1e-5) {
            continue;
          }
          best_g[nkey] = ng;

          Node3D next_node;
          next_node.x = nx;
          next_node.y = ny;
          next_node.yaw = nyaw;
          next_node.g = ng;
          next_node.h = h2d.query(nx, ny, gx, gy);
          next_node.dir = dir;
          next_node.steer_idx = s_idx;
          next_node.parent = cur_idx;

          const int next_idx = static_cast<int>(nodes.size());
          nodes.push_back(next_node);
          // Slight weighted A* factor (1.15) keeps 3D search crisp in < 35 ms on RPi5/x86
          open.push({ng + 1.15 * next_node.h, next_idx});
        }
      }
    }

    const int target_idx = (goal_idx >= 0) ? goal_idx : best_fallback_idx;

    // 3. Reconstruct chain of nodes and densify sub-steps for smooth tracking
    std::vector<int> chain;
    for (int idx = target_idx; idx >= 0; idx = nodes[static_cast<size_t>(idx)].parent) {
      chain.push_back(idx);
    }
    std::reverse(chain.begin(), chain.end());

    nav_msgs::msg::Path path_msg;
    path_msg.header.stamp = this->now();
    path_msg.header.frame_id = frame;

    int reverse_steps = 0;
    int gear_switches = 0;
    int prev_dir = 0;

    auto pushPose = [&](double px, double py, double pyaw, int dir) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = path_msg.header;
      ps.pose.position.x = px;
      ps.pose.position.y = py;
      // Encode direction in Z (+0.02 = forward, -0.02 = reverse) for bidirectional Pure Pursuit
      ps.pose.position.z = (dir >= 0) ? 0.02 : -0.02;
      ps.pose.orientation.z = std::sin(0.5 * pyaw);
      ps.pose.orientation.w = std::cos(0.5 * pyaw);
      path_msg.poses.push_back(ps);
    };

    if (chain.size() >= 2) {
      for (size_t k = 1; k < chain.size(); ++k) {
        const Node3D &from = nodes[static_cast<size_t>(chain[k - 1])];
        const Node3D &to = nodes[static_cast<size_t>(chain[k])];
        const double delta = steers[static_cast<size_t>(to.steer_idx)];
        const double tan_d = std::tan(delta);

        if (to.dir < 0) ++reverse_steps;
        if (prev_dir != 0 && to.dir != prev_dir) ++gear_switches;
        prev_dir = to.dir;

        double px = from.x;
        double py = from.y;
        double pyaw = from.yaw;
        if (k == 1) {
          pushPose(px, py, pyaw, to.dir);
        }
        for (int step = 0; step < sub_steps_; ++step) {
          px += static_cast<double>(to.dir) * ds * std::cos(pyaw);
          py += static_cast<double>(to.dir) * ds * std::sin(pyaw);
          pyaw = wrapAngle(pyaw + static_cast<double>(to.dir) * (ds / wheelbase_m_) * tan_d);
          pushPose(px, py, pyaw, to.dir);
        }
      }
    }

    // 4. Collision-checked intra-segment smoothing (keeps start, goal, and gear cusps fixed)
    if (path_msg.poses.size() >= 5) {
      auto dirOf = [](const geometry_msgs::msg::PoseStamped &p) {
        return (p.pose.position.z < 0.0) ? -1 : 1;
      };
      size_t seg_start = 0;
      while (seg_start < path_msg.poses.size()) {
        const int seg_dir = dirOf(path_msg.poses[seg_start]);
        size_t seg_end = seg_start;
        while (seg_end + 1 < path_msg.poses.size() && dirOf(path_msg.poses[seg_end + 1]) == seg_dir) {
          ++seg_end;
        }
        if (seg_end > seg_start + 3) {
          for (int iter = 0; iter < 6; ++iter) {
            for (size_t i = seg_start + 1; i < seg_end; ++i) {
              const double mx = 0.5 * (path_msg.poses[i - 1].pose.position.x +
                                       path_msg.poses[i + 1].pose.position.x);
              const double my = 0.5 * (path_msg.poses[i - 1].pose.position.y +
                                       path_msg.poses[i + 1].pose.position.y);
              const double nx = path_msg.poses[i].pose.position.x + 0.35 * (mx - path_msg.poses[i].pose.position.x);
              const double ny = path_msg.poses[i].pose.position.y + 0.35 * (my - path_msg.poses[i].pose.position.y);
              const double tx = path_msg.poses[i + 1].pose.position.x - path_msg.poses[i - 1].pose.position.x;
              const double ty = path_msg.poses[i + 1].pose.position.y - path_msg.poses[i - 1].pose.position.y;
              double nyaw = std::atan2(ty, tx);
              if (seg_dir < 0) nyaw = wrapAngle(nyaw + M_PI);
              int c_chk = 0;
              if (isPoseValid(grid, nx, ny, nyaw, c_chk)) {
                path_msg.poses[i].pose.position.x = nx;
                path_msg.poses[i].pose.position.y = ny;
                path_msg.poses[i].pose.orientation.z = std::sin(0.5 * nyaw);
                path_msg.poses[i].pose.orientation.w = std::cos(0.5 * nyaw);
              }
            }
          }
        }
        seg_start = seg_end + 1;
      }
    }

    const double plan_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();

    std_msgs::msg::Float64 t_msg;
    t_msg.data = plan_ms;
    plan_time_pub_->publish(t_msg);

    if (path_msg.poses.size() >= 2) {
      plan_pub_->publish(path_msg);
      RCLCPP_INFO(
          get_logger(),
          "Hybrid A* %s in %.2f ms (exp=%d, pts=%zu, rev_arcs=%d, gear_switches=%d, goal_err=%.2fm)",
          (goal_idx >= 0) ? "SUCCESS" : "PARTIAL",
          plan_ms, expansions, path_msg.poses.size(), reverse_steps, gear_switches,
          std::hypot(gx - path_msg.poses.back().pose.position.x,
                     gy - path_msg.poses.back().pose.position.y));
    } else {
      RCLCPP_WARN(get_logger(), "Hybrid A* failed to expand from (%.2f, %.2f) -> (%.2f, %.2f) in %.2f ms",
                  sx, sy, gx, gy, plan_ms);
    }
  }

  std::string costmap_topic_;
  std::string goal_topic_;
  std::string output_plan_topic_;
  std::string base_frame_;

  double wheelbase_m_ = 0.26;
  double max_steer_rad_ = 0.50;
  double step_length_m_ = 0.24;
  int sub_steps_ = 6;
  double xy_resolution_m_ = 0.08;
  int yaw_bins_ = 24;
  double goal_tolerance_m_ = 0.32;
  int obstacle_threshold_ = 82;
  double reverse_penalty_ = 2.0;
  double switch_penalty_ = 0.8;
  double steer_penalty_ = 0.08;
  double cost_weight_ = 0.008;
  int max_expansions_ = 35000;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  nav_msgs::msg::OccupancyGrid::SharedPtr latest_costmap_;
  nav_msgs::msg::Odometry::SharedPtr latest_odom_;

  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr plan_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr plan_time_pub_;
};

}  // namespace rc_autonomy

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_autonomy::HybridAStarNode>());
  rclcpp::shutdown();
  return 0;
}

// Copyright 2026 Remigiusz Lesny
// C++17 + Eigen3 C^2 cubic B-Spline trajectory optimizer with OccupancyGrid collision checking
// and iterative smoothing fallback for Ackermann autonomous navigation (ROS 2 Jazzy).

#include <Eigen/Dense>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace rc_autonomy {

struct Point2D {
  double x = 0.0;
  double y = 0.0;
};

class BSplineTrajectoryNode : public rclcpp::Node {
public:
  BSplineTrajectoryNode() : Node("bspline_trajectory_node") {
    input_plan_topic_ = this->declare_parameter<std::string>("input_plan_topic", "/plan");
    output_plan_topic_ = this->declare_parameter<std::string>("output_plan_topic", "/smoothed_plan");
    costmap_topic_ = this->declare_parameter<std::string>("costmap_topic", "/global_costmap/costmap");

    min_point_spacing_m_ = this->declare_parameter<double>("min_point_spacing_m", 0.08);
    sample_resolution_m_ = this->declare_parameter<double>("sample_resolution_m", 0.05);
    initial_smoothing_s_ = this->declare_parameter<double>("initial_smoothing_s", 0.5);
    smoothing_step_ = this->declare_parameter<double>("smoothing_step", 0.1);
    lambda_scale_ = this->declare_parameter<double>("lambda_scale", 25.0);
    // OccupancyGrid values are 0..100 (50 corresponds to cost 127 in 0..254 costmap space)
    cost_threshold_ = this->declare_parameter<int>("cost_threshold", 50);

    auto map_qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        costmap_topic_, map_qos,
        [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
          latest_costmap_ = msg;
        });

    plan_sub_ = this->create_subscription<nav_msgs::msg::Path>(
        input_plan_topic_, rclcpp::QoS(10),
        std::bind(&BSplineTrajectoryNode::onPlan, this, std::placeholders::_1));

    smoothed_pub_ = this->create_publisher<nav_msgs::msg::Path>(
        output_plan_topic_, rclcpp::QoS(10));
    metrics_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
        "/bspline/metrics", rclcpp::QoS(10));

    RCLCPP_INFO(
        get_logger(),
        "bspline_trajectory_node ready (%s -> %s | s=%.2f, step=%.2f, ds=%.2fm, cost_thr=%d)",
        input_plan_topic_.c_str(), output_plan_topic_.c_str(),
        initial_smoothing_s_, smoothing_step_, sample_resolution_m_, cost_threshold_);
  }

private:
  // Recursive Cox-de Boor B-spline basis function N_{i,k}(t)
  static double coxDeBoor(int i, int k, double t, const std::vector<double> &knots) {
    if (k == 0) {
      // Handle right endpoint inclusivity at the end of clamped knot vector
      if (t == knots.back() && knots[i] < knots[i + 1] && knots[i + 1] == knots.back()) {
        return 1.0;
      }
      return (t >= knots[i] && t < knots[i + 1]) ? 1.0 : 0.0;
    }
    double val = 0.0;
    const double d1 = knots[i + k] - knots[i];
    if (d1 > 1e-12) {
      val += ((t - knots[i]) / d1) * coxDeBoor(i, k - 1, t, knots);
    }
    const double d2 = knots[i + k + 1] - knots[i + 1];
    if (d2 > 1e-12) {
      val += ((knots[i + k + 1] - t) / d2) * coxDeBoor(i + 1, k - 1, t, knots);
    }
    return val;
  }

  static double dist(const Point2D &a, const Point2D &b) {
    return std::hypot(b.x - a.x, b.y - a.y);
  }

  static std::vector<Point2D> deduplicateAndDecimate(
      const std::vector<Point2D> &pts, double min_spacing) {
    if (pts.size() <= 2) {
      return pts;
    }
    std::vector<Point2D> out;
    out.reserve(pts.size());
    out.push_back(pts.front());
    for (size_t i = 1; i + 1 < pts.size(); ++i) {
      if (dist(out.back(), pts[i]) >= min_spacing) {
        out.push_back(pts[i]);
      }
    }
    if (dist(out.back(), pts.back()) < 1e-4 && out.size() > 1) {
      out.back() = pts.back();
    } else {
      out.push_back(pts.back());
    }
    return out;
  }

  // Penalized C^2 control-point smoothing solving (I + lambda * D2^T D2) P = Q with fixed endpoints
  std::vector<Point2D> smoothControlPoints(const std::vector<Point2D> &q, double s) const {
    const int n = static_cast<int>(q.size());
    if (n < 4 || s <= 1e-6) {
      return q;
    }

    const double lambda = lambda_scale_ * s * s;
    Eigen::MatrixXd A = Eigen::MatrixXd::Identity(n, n);
    Eigen::MatrixXd D2 = Eigen::MatrixXd::Zero(n - 2, n);
    for (int i = 0; i < n - 2; ++i) {
      D2(i, i) = 1.0;
      D2(i, i + 1) = -2.0;
      D2(i, i + 2) = 1.0;
    }
    A += lambda * (D2.transpose() * D2);

    // Pin start and end waypoints exactly
    A.row(0).setZero();
    A(0, 0) = 1.0;
    A.row(n - 1).setZero();
    A(n - 1, n - 1) = 1.0;

    Eigen::VectorXd qx(n), qy(n);
    for (int i = 0; i < n; ++i) {
      qx(i) = q[i].x;
      qy(i) = q[i].y;
    }

    const Eigen::PartialPivLU<Eigen::MatrixXd> solver(A);
    const Eigen::VectorXd px = solver.solve(qx);
    const Eigen::VectorXd py = solver.solve(qy);

    std::vector<Point2D> ctrl(n);
    for (int i = 0; i < n; ++i) {
      ctrl[i] = {px(i), py(i)};
    }
    return ctrl;
  }

  // Evaluate clamped cubic (k=3) B-spline curve sampled at target spatial resolution
  std::vector<Point2D> evaluateCubicBSpline(const std::vector<Point2D> &ctrl) const {
    const int n = static_cast<int>(ctrl.size());
    constexpr int k = 3;
    if (n < k + 1) {
      return ctrl;
    }

    double approx_len = 0.0;
    for (int i = 1; i < n; ++i) {
      approx_len += dist(ctrl[i - 1], ctrl[i]);
    }
    const int num_samples = std::max(
        n, static_cast<int>(std::ceil(approx_len / std::max(sample_resolution_m_, 0.01))) + 1);

    // Clamped uniform knot vector of length n + k + 1
    const int m = n + k + 1;
    std::vector<double> knots(m, 0.0);
    const int internal_spans = n - k;
    for (int i = 0; i < m; ++i) {
      if (i <= k) {
        knots[i] = 0.0;
      } else if (i >= n) {
        knots[i] = 1.0;
      } else {
        knots[i] = static_cast<double>(i - k) / static_cast<double>(internal_spans);
      }
    }

    std::vector<Point2D> curve;
    curve.reserve(static_cast<size_t>(num_samples));
    for (int s_idx = 0; s_idx < num_samples; ++s_idx) {
      const double t = static_cast<double>(s_idx) / static_cast<double>(num_samples - 1);
      double x = 0.0;
      double y = 0.0;
      for (int i = 0; i < n; ++i) {
        const double b = coxDeBoor(i, k, t, knots);
        if (b > 0.0) {
          x += b * ctrl[i].x;
          y += b * ctrl[i].y;
        }
      }
      curve.push_back({x, y});
    }
    return curve;
  }

  bool isCollisionFree(const std::vector<Point2D> &pts) const {
    if (!latest_costmap_ || latest_costmap_->info.resolution <= 0.0f) {
      return true;
    }
    const auto &info = latest_costmap_->info;
    const double ox = info.origin.position.x;
    const double oy = info.origin.position.y;
    const double res = static_cast<double>(info.resolution);
    const int width = static_cast<int>(info.width);
    const int height = static_cast<int>(info.height);

    for (const auto &p : pts) {
      const int gx = static_cast<int>(std::floor((p.x - ox) / res));
      const int gy = static_cast<int>(std::floor((p.y - oy) / res));
      if (gx < 0 || gy < 0 || gx >= width || gy >= height) {
        continue;
      }
      const int8_t cell = latest_costmap_->data[static_cast<size_t>(gy * width + gx)];
      if (cell >= cost_threshold_) {
        return false;
      }
    }
    return true;
  }

  // Menger curvature stats (max_kappa, mean_kappa) [1/m]
  static std::pair<double, double> computeCurvatureStats(const std::vector<Point2D> &pts) {
    if (pts.size() < 3) {
      return {0.0, 0.0};
    }
    double max_k = 0.0;
    double sum_k = 0.0;
    int count = 0;
    for (size_t i = 1; i + 1 < pts.size(); ++i) {
      const double ax = pts[i].x - pts[i - 1].x;
      const double ay = pts[i].y - pts[i - 1].y;
      const double bx = pts[i + 1].x - pts[i].x;
      const double by = pts[i + 1].y - pts[i].y;
      const double cx = pts[i + 1].x - pts[i - 1].x;
      const double cy = pts[i + 1].y - pts[i - 1].y;

      const double la = std::hypot(ax, ay);
      const double lb = std::hypot(bx, by);
      const double lc = std::hypot(cx, cy);
      const double denom = la * lb * lc;
      if (denom < 1e-9) {
        continue;
      }
      const double cross = std::abs(ax * by - ay * bx);
      const double k = (2.0 * cross) / denom;
      max_k = std::max(max_k, k);
      sum_k += k;
      ++count;
    }
    return {max_k, count > 0 ? (sum_k / static_cast<double>(count)) : 0.0};
  }

  void onPlan(const nav_msgs::msg::Path::SharedPtr msg) {
    const auto t_start = std::chrono::steady_clock::now();

    if (msg->poses.size() < 2) {
      smoothed_pub_->publish(*msg);
      return;
    }

    std::vector<Point2D> raw_pts;
    raw_pts.reserve(msg->poses.size());
    for (const auto &ps : msg->poses) {
      raw_pts.push_back({ps.pose.position.x, ps.pose.position.y});
    }

    const auto [raw_max_k, raw_mean_k] = computeCurvatureStats(raw_pts);
    const auto decimated = deduplicateAndDecimate(raw_pts, min_point_spacing_m_);

    std::vector<Point2D> chosen = raw_pts;
    bool fallback_used = true;
    double used_s = 0.0;

    if (decimated.size() >= 4) {
      for (double s = initial_smoothing_s_; s >= -1e-6; s -= smoothing_step_) {
        const double clamped_s = std::max(0.0, s);
        const auto ctrl = smoothControlPoints(decimated, clamped_s);
        const auto candidate = evaluateCubicBSpline(ctrl);
        if (isCollisionFree(candidate)) {
          chosen = candidate;
          fallback_used = false;
          used_s = clamped_s;
          break;
        }
      }
    }

    // Build output nav_msgs/Path with analytical tangent orientation atan2(dy, dx)
    nav_msgs::msg::Path out;
    out.header = msg->header;
    out.poses.reserve(chosen.size());

    for (size_t i = 0; i < chosen.size(); ++i) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = msg->header;
      ps.pose.position.x = chosen[i].x;
      ps.pose.position.y = chosen[i].y;
      ps.pose.position.z = 0.0;

      double dx = 1.0, dy = 0.0;
      if (i + 1 < chosen.size() && i > 0) {
        dx = chosen[i + 1].x - chosen[i - 1].x;
        dy = chosen[i + 1].y - chosen[i - 1].y;
      } else if (i + 1 < chosen.size()) {
        dx = chosen[i + 1].x - chosen[i].x;
        dy = chosen[i + 1].y - chosen[i].y;
      } else if (i > 0) {
        dx = chosen[i].x - chosen[i - 1].x;
        dy = chosen[i].y - chosen[i - 1].y;
      }
      const double yaw = std::atan2(dy, dx);
      ps.pose.orientation.z = std::sin(0.5 * yaw);
      ps.pose.orientation.w = std::cos(0.5 * yaw);
      out.poses.push_back(ps);
    }

    const auto [smooth_max_k, smooth_mean_k] = computeCurvatureStats(chosen);
    const double solve_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t_start).count();

    smoothed_pub_->publish(out);

    std_msgs::msg::Float64MultiArray metrics;
    metrics.data = {
        raw_max_k, smooth_max_k, raw_mean_k, smooth_mean_k,
        solve_ms, fallback_used ? 1.0 : 0.0, used_s};
    metrics_pub_->publish(metrics);

    RCLCPP_INFO(
        get_logger(),
        "Smoothed path: %zu -> %zu pts | kappa_max: %.2f -> %.2f [1/m] | s=%.2f | fallback=%s | %.2f ms",
        raw_pts.size(), chosen.size(), raw_max_k, smooth_max_k, used_s,
        fallback_used ? "YES" : "NO", solve_ms);
  }

  std::string input_plan_topic_;
  std::string output_plan_topic_;
  std::string costmap_topic_;
  double min_point_spacing_m_ = 0.08;
  double sample_resolution_m_ = 0.05;
  double initial_smoothing_s_ = 0.5;
  double smoothing_step_ = 0.1;
  double lambda_scale_ = 25.0;
  int cost_threshold_ = 50;

  nav_msgs::msg::OccupancyGrid::SharedPtr latest_costmap_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plan_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr smoothed_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr metrics_pub_;
};

}  // namespace rc_autonomy

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rc_autonomy::BSplineTrajectoryNode>());
  rclcpp::shutdown();
  return 0;
}

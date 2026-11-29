"""Comparative navigation launcher: Variant A (Nav2 Baseline) vs Variant B (Custom C++17 B-Spline + Pure Pursuit).

Usage:
  Variant A (Nav2 Baseline):
    ros2 launch rc_autonomy nav_compare.launch.py variant:=nav2
  Variant B (Custom C^2 B-Spline + Regulated Pure Pursuit + LiDAR E-Stop):
    ros2 launch rc_autonomy nav_compare.launch.py variant:=custom

Assumes perception/localization (rc-slam.service) and control arbitration (rc-control.service) are active.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rc_autonomy")
    nav2_params = os.path.join(pkg_share, "config", "nav2_baseline.yaml")

    variant_arg = DeclareLaunchArgument(
        "variant",
        default_value="custom",
        description="Navigation variant to benchmark: 'nav2' (Variant A) or 'custom' (Variant B)",
    )
    v_min_arg = DeclareLaunchArgument(
        "v_min_mps",
        default_value="0.20",
        description="Minimum cornering speed [m/s] for Variant B",
    )
    v_max_arg = DeclareLaunchArgument(
        "v_max_mps",
        default_value="0.55",
        description="Maximum straight-line speed [m/s] for Variant B",
    )
    log_dir_arg = DeclareLaunchArgument(
        "log_dir",
        default_value="/home/rem/dev/ros2_ws/logs",
        description="Output directory for CSV benchmark telemetry",
    )

    variant = LaunchConfiguration("variant")
    is_nav2 = IfCondition(PythonExpression(["'", variant, "' == 'nav2'"]))
    is_custom = IfCondition(PythonExpression(["'", variant, "' == 'custom'"]))

    # Shared Nav2 Global Planner (A*) + Global Costmap (used by BOTH Variant A and Variant B for fair comparison)
    planner_server = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=[nav2_params],
    )

    # Variant A only: Nav2 RegulatedPurePursuitController -> /cmd_vel_nav (into twist_mux)
    controller_server = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        condition=is_nav2,
        parameters=[nav2_params],
        remappings=[("cmd_vel", "/cmd_vel_nav")],
    )

    behavior_server = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        condition=is_nav2,
        parameters=[nav2_params],
    )

    bt_navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        condition=is_nav2,
        parameters=[nav2_params],
    )

    # Lifecycle managers (Variant A manages full Nav2 stack; Variant B manages planner_server only)
    lifecycle_mgr_nav2 = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        condition=is_nav2,
        parameters=[
            {
                "autostart": True,
                "node_names": [
                    "planner_server",
                    "controller_server",
                    "behavior_server",
                    "bt_navigator",
                ],
            }
        ],
    )

    lifecycle_mgr_custom = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_planner",
        output="screen",
        condition=is_custom,
        parameters=[
            {
                "autostart": True,
                "node_names": ["planner_server"],
            }
        ],
    )

    # Variant B only: Custom C++17 C^2 B-Spline trajectory optimizer + Regulated Pure Pursuit + LiDAR E-Stop
    bspline_node = Node(
        package="rc_autonomy",
        executable="bspline_trajectory_node",
        name="bspline_trajectory_node",
        output="screen",
        condition=is_custom,
        parameters=[
            {
                "input_plan_topic": "/plan",
                "output_plan_topic": "/smoothed_plan",
                "costmap_topic": "/global_costmap/costmap",
                "min_point_spacing_m": 0.08,
                "sample_resolution_m": 0.05,
                "initial_smoothing_s": 0.5,
                "smoothing_step": 0.1,
                "cost_threshold": 50,
            }
        ],
    )

    pure_pursuit_node = Node(
        package="rc_autonomy",
        executable="pure_pursuit_node",
        name="pure_pursuit_node",
        output="screen",
        condition=is_custom,
        parameters=[
            {
                "path_topic": "/smoothed_plan",
                "scan_topic": "/ldlidar_node/scan",
                "odom_topic": "/odometry/filtered",
                "cmd_topic": "/cmd_vel_nav",
                "rate_hz": 20.0,
                "wheelbase_m": 0.26,
                "lookahead_dist_m": 0.65,
                "max_steer_rad": 0.50,
                "v_min_mps": LaunchConfiguration("v_min_mps"),
                "v_max_mps": LaunchConfiguration("v_max_mps"),
                "estop_distance_m": 0.20,
                "estop_min_beams": 4,
            }
        ],
    )

    # Variant B helper: connects RViz2 '2D Goal Pose' (/goal_pose) to planner_server -> /plan
    goal_bridge = Node(
        package="rc_autonomy",
        executable="goal_to_plan_client.py",
        name="goal_to_plan_client",
        output="screen",
        condition=is_custom,
    )

    # Shared CSV Benchmark Logger (logs Variant A or Variant B cleanly at 20 Hz)
    benchmark_logger = Node(
        package="rc_autonomy",
        executable="nav_benchmark_logger",
        name="nav_benchmark_logger",
        output="screen",
        parameters=[
            {
                "variant": PythonExpression(
                    ["'nav2_baseline' if '", variant, "' == 'nav2' else 'custom_bspline'"]
                ),
                "output_dir": LaunchConfiguration("log_dir"),
                "ref_path_topic": PythonExpression(
                    ["'/plan' if '", variant, "' == 'nav2' else '/smoothed_plan'"]
                ),
                "rate_hz": 20.0,
            }
        ],
    )

    return LaunchDescription(
        [
            variant_arg,
            v_min_arg,
            v_max_arg,
            log_dir_arg,
            planner_server,
            controller_server,
            behavior_server,
            bt_navigator,
            lifecycle_mgr_nav2,
            lifecycle_mgr_custom,
            bspline_node,
            pure_pursuit_node,
            goal_bridge,
            benchmark_logger,
        ]
    )

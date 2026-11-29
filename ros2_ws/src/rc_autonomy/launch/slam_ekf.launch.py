"""Full perception, EKF sensor fusion (rf2o + BNO085), and live online async SLAM launch."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("rc_autonomy")
    slam_share = get_package_share_directory("slam_toolbox")

    ekf_config = os.path.join(pkg_share, "config", "ekf.yaml")
    slam_config = os.path.join(pkg_share, "config", "slam_toolbox.yaml")

    launch_slam_arg = DeclareLaunchArgument(
        "launch_slam",
        default_value="true",
        description="Launch slam_toolbox online async mapping",
    )

    sensors_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share, "launch", "bringup_sensors.launch.py")
        )
    )

    # Laser odometry from D300/LD19 scans (publish_tf=False because EKF owns odom->base_footprint)
    rf2o_node = Node(
        package="rf2o_laser_odometry",
        executable="rf2o_laser_odometry_node",
        name="rf2o_laser_odometry",
        output="screen",
        parameters=[
            {
                "laser_scan_topic": "/ldlidar_node/scan",
                "odom_topic": "/odom_rf2o",
                "publish_tf": False,
                "base_frame_id": "base_footprint",
                "odom_frame_id": "odom",
                "init_pose_from_topic": "",
                "freq": 10.0,
            }
        ],
    )

    # EKF fusing /odom_rf2o + /imu/data -> /odometry/filtered + TF odom->base_footprint
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        output="screen",
        parameters=[ekf_config],
    )

    # Online Async SLAM Toolbox (handles lifecycle configure/activate automatically in Jazzy)
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_share, "launch", "online_async_launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("launch_slam")),
        launch_arguments={
            "slam_params_file": slam_config,
            "use_sim_time": "false",
        }.items(),
    )

    return LaunchDescription(
        [
            launch_slam_arg,
            sensors_launch,
            rf2o_node,
            ekf_node,
            slam_launch,
        ]
    )

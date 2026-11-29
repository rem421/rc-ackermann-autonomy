"""Bringup launch file for RC car TF tree, BNO085 IMU, and D300/LD19 LiDAR."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory("rc_autonomy")
    urdf_path = os.path.join(pkg_share, "urdf", "rc_car.urdf.xacro")

    ldlidar_share = get_package_share_directory("ldlidar_node")
    lidar_config_path = os.path.join(ldlidar_share, "params", "ldlidar.yaml")
    lifecycle_mgr_config = os.path.join(ldlidar_share, "params", "lifecycle_mgr.yaml")

    launch_lidar_arg = DeclareLaunchArgument(
        "launch_lidar",
        default_value="true",
        description="Launch the LDROBOT D300/LD19 LiDAR lifecycle node",
    )
    use_mag_arg = DeclareLaunchArgument(
        "use_magnetometer",
        default_value="false",
        description="Use 9-DOF ROTATION_VECTOR (true) or mag-free 6-DOF GAME_ROTATION_VECTOR (false)",
    )
    imu_rate_arg = DeclareLaunchArgument(
        "imu_rate_hz",
        default_value="50.0",
        description="BNO085 IMU publication frequency in Hz",
    )

    robot_description = ParameterValue(Command(["xacro ", urdf_path]), value_type=str)

    # Single authoritative robot_state_publisher for the full RC car URDF (chassis + LiDAR + IMU)
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    bno085_node = Node(
        package="rc_autonomy",
        executable="bno085_imu_node",
        name="bno085_imu_node",
        output="screen",
        parameters=[
            {
                "i2c_device": "/dev/i2c-1",
                "i2c_address": 0x4A,
                "frame_id": "imu_link",
                "rate_hz": LaunchConfiguration("imu_rate_hz"),
                "use_magnetometer": LaunchConfiguration("use_magnetometer"),
                "use_linear_acceleration": True,
            }
        ],
    )

    # Load LDROBOT component directly so ldlidar_bringup's extra robot_state_publisher does not collide with ours
    ldlidar_container = ComposableNodeContainer(
        name="ldlidar_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_isolated",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_lidar")),
        composable_node_descriptions=[
            ComposableNode(
                package="ldlidar_component",
                plugin="ldlidar::LdLidarComponent",
                name="ldlidar_node",
                parameters=[lidar_config_path],
                extra_arguments=[{"use_intra_process_comms": True}],
            )
        ],
    )

    lifecycle_mgr = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager",
        output="screen",
        condition=IfCondition(LaunchConfiguration("launch_lidar")),
        parameters=[lifecycle_mgr_config],
    )

    return LaunchDescription(
        [
            launch_lidar_arg,
            use_mag_arg,
            imu_rate_arg,
            robot_state_pub,
            bno085_node,
            ldlidar_container,
            lifecycle_mgr,
        ]
    )

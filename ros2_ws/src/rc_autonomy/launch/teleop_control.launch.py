"""Launch file for priority command arbitration (twist_mux_node) and Arduino UART bridge."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    serial_port_arg = DeclareLaunchArgument(
        "serial_port",
        default_value="/dev/arduino_rc",
        description="Dedicated udev symlink or UART device for Arduino Pro Mini",
    )
    max_speed_arg = DeclareLaunchArgument(
        "max_speed_mps",
        default_value="1.5",
        description="Maximum longitudinal speed clamp [m/s]",
    )

    twist_mux = Node(
        package="rc_autonomy",
        executable="twist_mux_node",
        name="twist_mux_node",
        output="screen",
        parameters=[
            {
                "rate_hz": 20.0,
                "teleop_timeout_s": 0.5,
                "nav_timeout_s": 0.5,
            }
        ],
    )

    serial_bridge = Node(
        package="rc_autonomy",
        executable="serial_bridge_node",
        name="serial_bridge_node",
        output="screen",
        parameters=[
            {
                "serial_port": LaunchConfiguration("serial_port"),
                "baudrate": 115200,
                "wheelbase_m": 0.26,
                "max_speed_mps": LaunchConfiguration("max_speed_mps"),
                "max_steer_rad": 0.50,
                "cmd_timeout_s": 0.5,
                "rate_hz": 20.0,
            }
        ],
    )

    return LaunchDescription(
        [
            serial_port_arg,
            max_speed_arg,
            twist_mux,
            serial_bridge,
        ]
    )

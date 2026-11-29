#!/usr/bin/env python3
"""Standalone ROS 2 keyboard teleoperation client for the 1:10 Ackermann RC car.

Runs directly on the NixOS base station (inside Distrobox `ros`) or on RPi5 with
zero compilation required. Publishes /cmd_vel_teleop (priority 50 in twist_mux)
and /estop (priority 100 in twist_mux).
"""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool

HELP_TEXT = """
====================================================
  RC Ackermann Keyboard Teleop (/cmd_vel_teleop)
====================================================
  W / S   : Forward / Reverse speed step
  A / D   : Steer Left / Right
  X       : Stop & center steering
  Q / E   : Decrease / Increase speed limit
  SPACE   : EMERGENCY STOP (/estop = true)
  R       : Release E-Stop (/estop = false)
  Ctrl+C  : Safe stop & quit
====================================================
"""


class KeyboardTeleop(Node):
    def __init__(self):
        super().__init__("rc_keyboard_teleop")
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel_teleop", 10)
        self.estop_pub = self.create_publisher(Bool, "/estop", 10)

        self.max_speed = 0.50       # Safe indoor starting limit [m/s]
        self.speed_step = 0.05      # Fine [m/s] step (~3 us ESC PWM per tap)
        self.steer_step = 0.10      # [rad] per keypress
        self.max_steer = 0.50       # [rad] (~28.6 deg)

        self.target_v = 0.0
        self.target_steer = 0.0
        self.estop = False

    def publish_cmd(self):
        msg = Twist()
        if not self.estop:
            msg.linear.x = float(self.target_v)
            # When moving, convert steering angle to bicycle yaw rate; when stationary, pass angle directly.
            if abs(self.target_v) > 0.05:
                # omega = v * tan(delta) / L (L = 0.26 m)
                import math
                msg.angular.z = float(self.target_v * math.tan(self.target_steer) / 0.26)
            else:
                msg.angular.z = float(self.target_steer)
        self.cmd_pub.publish(msg)

    def publish_estop(self, state: bool):
        self.estop = state
        if state:
            self.target_v = 0.0
            self.target_steer = 0.0
        msg = Bool()
        msg.data = state
        self.estop_pub.publish(msg)
        self.publish_cmd()

    def est_esc_us(self) -> int:
        v = self.target_v
        if self.estop or abs(v) <= 0.02:
            return 1500
        if v > 0.02:
            return round(1554 + ((min(v, 1.0) - 0.02) / 0.98) * (1610 - 1554))
        return round(1446 - ((min(-v, 1.0) - 0.02) / 0.98) * (1446 - 1390))

    def print_status(self):
        state = "ESTOP!" if self.estop else "ACTIVE"
        sys.stdout.write(
            f"\r[{state:6s}] v={self.target_v:+.2f} m/s (~{self.est_esc_us()} us, max {self.max_speed:.2f}) | "
            f"steer={self.target_steer:+.2f} rad   "
        )
        sys.stdout.flush()


def get_key(timeout_s: float = 0.05) -> str:
    rlist, _, _ = select.select([sys.stdin], [], [], timeout_s)
    if rlist:
        return sys.stdin.read(1)
    return ""


def main():
    old_settings = termios.tcgetattr(sys.stdin)
    rclpy.init()
    node = KeyboardTeleop()

    print(HELP_TEXT)
    node.print_status()

    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            key = get_key(0.05)
            if key == "\x03":  # Ctrl+C
                break
            elif key == " ":
                node.publish_estop(True)
            elif key in ("r", "R"):
                node.publish_estop(False)
            elif key in ("x", "X"):
                node.target_v = 0.0
                node.target_steer = 0.0
            elif key in ("w", "W"):
                if not node.estop:
                    node.target_v = min(node.max_speed, node.target_v + node.speed_step)
            elif key in ("s", "S"):
                if not node.estop:
                    node.target_v = max(-node.max_speed, node.target_v - node.speed_step)
            elif key in ("a", "A"):
                if not node.estop:
                    node.target_steer = min(node.max_steer, node.target_steer + node.steer_step)
            elif key in ("d", "D"):
                if not node.estop:
                    node.target_steer = max(-node.max_steer, node.target_steer - node.steer_step)
            elif key in ("e", "E"):
                node.max_speed = min(1.50, round(node.max_speed + 0.10, 2))
            elif key in ("q", "Q"):
                node.max_speed = max(0.20, round(node.max_speed - 0.10, 2))
                node.target_v = max(-node.max_speed, min(node.max_speed, node.target_v))

            node.publish_cmd()
            node.print_status()
            rclpy.spin_once(node, timeout_sec=0.0)
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)
        node.target_v = 0.0
        node.target_steer = 0.0
        node.publish_cmd()
        print("\nStopped safely.")
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Bridges RViz2 '2D Goal Pose' (/goal_pose) to Nav2 planner_server ComputePathToPose action
for Variant B (custom C++17 B-Spline + Regulated Pure Pursuit) so both Variant A and Variant B
are triggered identically with a single click in RViz2.
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.action import ActionClient
from rclpy.node import Node


class GoalToPlanClient(Node):
    def __init__(self):
        super().__init__("goal_to_plan_client")
        self.action_client = ActionClient(self, ComputePathToPose, "compute_path_to_pose")
        self.plan_pub = self.create_publisher(Path, "/plan", 10)
        self.goal_sub = self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
        self.get_logger().info(
            "goal_to_plan_client ready: click '2D Goal Pose' in RViz2 to plan A* -> B-Spline -> Pure Pursuit."
        )

    def on_goal(self, msg: PoseStamped):
        if not self.action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error("Nav2 planner_server action 'compute_path_to_pose' unavailable.")
            return

        req = ComputePathToPose.Goal()
        req.goal = msg
        req.planner_id = "GridBased"
        req.use_start = False  # planner_server automatically uses current robot TF pose

        self.get_logger().info(
            f"Requesting A* path to ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) in '{msg.header.frame_id}'"
        )
        future = self.action_client.send_goal_async(req)
        future.add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warn("ComputePathToPose goal was rejected by planner_server.")
            return
        res_future = goal_handle.get_result_async()
        res_future.add_done_callback(self.on_result)

    def on_result(self, future):
        result = future.result().result
        path = result.path
        if not path.poses:
            self.get_logger().warn("planner_server returned an empty path (goal may be in obstacle/unknown).")
            return
        self.get_logger().info(f"Received A* path ({len(path.poses)} poses); forwarding to /plan.")
        self.plan_pub.publish(path)


def main():
    rclpy.init()
    node = GoalToPlanClient()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

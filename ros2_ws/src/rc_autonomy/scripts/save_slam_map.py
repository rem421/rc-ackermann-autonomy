#!/usr/bin/env python3
"""Save the latest OccupancyGrid from /slam_map to a standard ROS .pgm + .yaml pair.

Usage:
    python3 ~/dev/rc_autonomy/scripts/save_slam_map.py --out ~/dev/rc_autonomy/maps/slam_track1
"""

import argparse
import os
import sys
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy


class SlamMapSaver(Node):
    def __init__(self, topic: str):
        super().__init__("slam_map_saver")
        self.msg = None
        qos_tl = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        qos_vol = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.sub_tl = self.create_subscription(OccupancyGrid, topic, self.cb, qos_tl)
        self.sub_vol = self.create_subscription(OccupancyGrid, topic, self.cb, qos_vol)

    def cb(self, msg: OccupancyGrid):
        if msg.info.width > 0 and msg.info.height > 0:
            self.msg = msg


def write_map(msg: OccupancyGrid, out_prefix: str):
    w = msg.info.width
    h = msg.info.height
    res = msg.info.resolution
    ox = msg.info.origin.position.x
    oy = msg.info.origin.position.y

    data = msg.data
    buf = bytearray(w * h)
    # Standard ROS map_saver trinary/scale encoding (row 0 = top = ymax)
    for iy in range(h):
        src_row = iy * w
        dst_row = (h - 1 - iy) * w
        for ix in range(w):
            v = data[src_row + ix]
            if v < 0:
                buf[dst_row + ix] = 205  # unknown
            else:
                # 0 (free) -> 254, 100 (occupied) -> 0
                buf[dst_row + ix] = max(0, min(254, int(round((100 - v) * 254.0 / 100.0))))

    os.makedirs(os.path.dirname(os.path.abspath(out_prefix)), exist_ok=True)
    pgm_path = f"{out_prefix}.pgm"
    yaml_path = f"{out_prefix}.yaml"
    with open(pgm_path, "wb") as f:
        f.write(f"P5\n{w} {h}\n255\n".encode("ascii"))
        f.write(buf)
    with open(yaml_path, "w", encoding="utf-8") as f:
        f.write(f"image: {os.path.basename(pgm_path)}\n")
        f.write("mode: scale\n")
        f.write(f"resolution: {res:.6f}\n")
        f.write(f"origin: [{ox:.6f}, {oy:.6f}, 0.0]\n")
        f.write("negate: 0\n")
        f.write("occupied_thresh: 0.65\n")
        f.write("free_thresh: 0.25\n")
    print(f"Saved SLAM map: {pgm_path} ({w}x{h} px, res={res:.3f} m/px, origin=({ox:.2f}, {oy:.2f}))")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--topic", default="/map")
    parser.add_argument("--out", required=True)
    parser.add_argument("--timeout", type=float, default=12.0)
    args = parser.parse_args()

    rclpy.init()
    node = SlamMapSaver(args.topic)
    t0 = time.monotonic()
    try:
        while rclpy.ok() and (time.monotonic() - t0) < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.2)
            # Wait ~1.5 s after first message to make sure we got the freshest scan-matched grid
            if node.msg is not None and (time.monotonic() - t0) > 1.5:
                break
        if node.msg is None:
            print(f"ERROR: No OccupancyGrid received on {args.topic} within {args.timeout}s", file=sys.stderr)
            sys.exit(1)
        write_map(node.msg, args.out)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

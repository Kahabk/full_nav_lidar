"""Find where the robot really is by matching the lidar scan to the whole map, and
tell AMCL. Use when RViz shows the scan off the walls.
    python3 tools/set_pose.py      (with navigation running, robot standing still)"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.srv import ClearEntireCostmap
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

sys.path.insert(0, str(Path(__file__).resolve().parent))
from odom_check import locate  # noqa: E402


def main():
    rclpy.init()
    node = rclpy.create_node("set_pose")
    got = []
    node.create_subscription(LaserScan, "scan", got.append, qos_profile_sensor_data)
    end = time.monotonic() + 5
    while not got and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not got:
        raise SystemExit("no /scan")
    s = got[-1]
    r = np.array(s.ranges)
    ang = s.angle_min + np.arange(len(r)) * s.angle_increment + math.pi     # lidar faces back
    ok = np.isfinite(r) & (r > 0.15) & (r < 12)
    x, y, a, fit = locate(np.stack([r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], 1)[::3])
    print(f"best match x={x:.2f} y={y:.2f} facing {math.degrees(a):.0f} deg, fit {fit:.0%}")
    if fit < 0.7:
        raise SystemExit("match too weak: move the robot somewhere with clear walls and retry")
    pub = node.create_publisher(PoseWithCovarianceStamped, "initialpose", 1)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(a / 2), math.cos(a / 2)
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.05 ** 2
    msg.pose.covariance[35] = 0.05 ** 2
    end = time.monotonic() + 1.5
    while time.monotonic() < end:
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.3)
    for srv in ("global_costmap/clear_entirely_global_costmap", "local_costmap/clear_entirely_local_costmap"):
        c = node.create_client(ClearEntireCostmap, srv)
        if c.wait_for_service(timeout_sec=3):
            rclpy.spin_until_future_complete(node, c.call_async(ClearEntireCostmap.Request()), timeout_sec=5)
    print("position set, old false walls cleared")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

"""Measure real wheel speed with lidar odometry (no encoders needed).
Run while mapping.launch.py is running, with ~1.5 m of clear space ahead.
    ros2 run robot_nav calibrate
Drives at full command (1.0) straight, then spins at full command, and prints
the values to put in config/robot.yaml and config/nav2_params.yaml."""
import math
import os
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Calibrate(Node):
    def __init__(self):
        super().__init__("calibrate")
        cfg = os.path.join(get_package_share_directory("robot_nav"), "config", "robot.yaml")
        with open(cfg) as f:
            shared = yaml.safe_load(f)["/**"]["ros__parameters"]
        self.track = shared["track_width"]
        self.vmax = shared["max_wheel_speed"]
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.odom = None
        self.create_subscription(Odometry, "odom_rf2o", self.on_odom, 10)

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def wait(self, sec, v=0.0, w=0.0):
        end = time.monotonic() + sec
        while time.monotonic() < end:
            msg = Twist()
            msg.linear.x, msg.angular.z = v, w
            self.pub.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.05)

    def run_test(self, v, w, settle=0.6, measure=2.0):
        self.wait(settle, v, w)              # skip the ramp-up
        x0, y0, a0 = self.odom
        turned, last = 0.0, a0
        end = time.monotonic() + measure
        while time.monotonic() < end:
            self.wait(0.05, v, w)
            a = self.odom[2]
            turned += math.atan2(math.sin(a - last), math.cos(a - last))
            last = a
        x1, y1, _ = self.odom
        self.wait(1.0)                       # stop
        # direction of travel relative to where the robot pointed at the start
        heading = math.atan2(y1 - y0, x1 - x0) - a0
        heading = math.atan2(math.sin(heading), math.cos(heading))
        return math.hypot(x1 - x0, y1 - y0) / measure, abs(turned) / measure, heading


def main():
    rclpy.init()
    node = Calibrate()
    try:
        end = time.monotonic() + 5.0
        while node.odom is None and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.odom is None:
            raise SystemExit("no /odom_rf2o: start mapping.launch.py first")
        if input("Robot will drive FORWARD about 1 m at full speed, then spin. Clear? [y/N] ") != "y":
            return
        v, _, heading = node.run_test(node.vmax, 0.0)                # both wheels 1.0
        _, w, _ = node.run_test(0.0, 2 * node.vmax / node.track)    # wheels -1.0 / +1.0
        spin_wheel = w * node.track / 2
        print(f"\nstraight, command 1.0: {v:.3f} m/s   -> robot.yaml max_wheel_speed: {v:.2f}")
        # Driving straight ahead must show as +x motion. An angle here means the
        # base_link->laser yaw is off by that much: new lidar_yaw = current - angle.
        print(f"travel direction seen by lidar odometry: {math.degrees(heading):+.0f} deg "
              f"-> if not ~0, launch with lidar_yaw:=<current yaw - ({heading:+.2f})> rad")
        print(f"spin, command 1.0:     {w:.2f} rad/s ({math.degrees(w):.0f} deg/s), "
              f"wheel {spin_wheel:.3f} m/s (TURN PWM)")
        print("Nav2 limits (about 70 % of these): "
              f"max_vel_x {0.7 * v:.2f}, max_vel_theta {0.7 * w:.2f}")
    finally:
        node.wait(0.3)
        node.destroy_node()
        rclpy.shutdown()

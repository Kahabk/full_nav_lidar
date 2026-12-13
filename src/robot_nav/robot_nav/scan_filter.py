"""/scan_raw -> /scan with the sector behind the robot blanked, so the person walking
behind with the laptop is not seen by rf2o, slam_toolbox, AMCL or the costmaps.
Blanked beams are set to +inf ("no return"): every consumer skips those, and none
uses them to clear the map. The sector is measured in base_link (robot rear), so it
follows the lidar_yaw of the base_link->laser transform."""
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


class ScanFilter(Node):
    def __init__(self):
        super().__init__("scan_filter")
        self.enabled = self.declare_parameter("rear_filter", True).value
        self.width = math.radians(self.declare_parameter("rear_sector_deg", 90.0).value)
        self.tf = Buffer()
        TransformListener(self.tf, self)
        self.rear = None                 # rear direction in the laser frame (rad)
        self.mask = None
        # reliable, like the lidar driver: rf2o subscribes reliable and would never
        # connect to a best-effort publisher (best-effort subscribers still connect)
        self.pub = self.create_publisher(LaserScan, "scan", 10)
        self.create_subscription(LaserScan, "scan_raw", self.on_scan, qos_profile_sensor_data)
        self.get_logger().info(
            f"rear filter {'ON' if self.enabled else 'off'}, "
            f"{math.degrees(self.width):.0f} deg behind the robot")

    def rear_in_laser(self, frame):
        try:
            q = self.tf.lookup_transform("base_link", frame, Time()).transform.rotation
        except Exception:
            self.get_logger().warn(f"waiting for base_link -> {frame} transform",
                                   throttle_duration_sec=2.0)
            return None
        laser_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return math.pi - laser_yaw

    def on_scan(self, msg):
        if not self.enabled:
            self.pub.publish(msg)
            return
        if self.rear is None:
            self.rear = self.rear_in_laser(msg.header.frame_id)
            if self.rear is None:
                return                   # never pass unfiltered scans
            self.get_logger().info(f"rear sector centred at {math.degrees(self.rear):.0f} deg (laser frame)")
        n = len(msg.ranges)
        if self.mask is None or len(self.mask) != n:
            ang = msg.angle_min + np.arange(n) * msg.angle_increment
            diff = np.angle(np.exp(1j * (ang - self.rear)))
            self.mask = np.abs(diff) <= self.width / 2
        ranges = np.asarray(msg.ranges, dtype=np.float32)
        ranges[self.mask] = np.inf
        msg.ranges = ranges.tolist()
        if msg.intensities and len(msg.intensities) == n:
            inten = np.asarray(msg.intensities, dtype=np.float32)
            inten[self.mask] = 0.0
            msg.intensities = inten.tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

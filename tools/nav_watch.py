"""Record what happens during a trip, to see when the robot gets lost.
    python3 tools/nav_watch.py      (with navigation running; Ctrl+C to stop)
Each half second: position on the map, how much of the scan lies on map walls
(low = lost), odometry position and the speed command. Saved to log/nav_watch.txt"""
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import Twist
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

ROOT = Path(__file__).resolve().parent.parent
meta = yaml.safe_load((ROOT / "maps" / "home.yaml").read_text())
img = cv2.imread(str(ROOT / "maps" / "home.pgm"), cv2.IMREAD_GRAYSCALE)
RES, (OX, OY) = meta["resolution"], meta["origin"][:2]
WALL = cv2.distanceTransform((img >= 100).astype(np.uint8), cv2.DIST_L2, 5) * RES


class Watcher:
    """Position on the map, scan-on-walls fit, odometry and speed command."""

    def __init__(self, node):
        self.tf = Buffer()
        TransformListener(self.tf, node)
        self.got = {"cmd": (0.0, 0.0)}
        node.create_subscription(LaserScan, "scan", lambda m: self.got.__setitem__("scan", m),
                                 qos_profile_sensor_data)
        node.create_subscription(Twist, "cmd_vel",
                                 lambda m: self.got.__setitem__("cmd", (m.linear.x, m.angular.z)), 10)

    def pose(self, parent, child):
        t = self.tf.lookup_transform(parent, child, Time()).transform
        q = t.rotation
        return (t.translation.x, t.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def fit(self):
        """Fraction of scan points within 15 cm of a map wall, using the current position."""
        s = self.got["scan"]
        r = np.array(s.ranges)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > 0.15) & (r < 12)
        x, y, a = self.pose("map", s.header.frame_id)
        px, py = x + r[ok] * np.cos(ang[ok] + a), y + r[ok] * np.sin(ang[ok] + a)
        c = ((px - OX) / RES).astype(int)
        row = img.shape[0] - 1 - ((py - OY) / RES).astype(int)
        inside = (c >= 0) & (c < img.shape[1]) & (row >= 0) & (row < img.shape[0])
        return float(np.sum(WALL[row[inside], c[inside]] < 0.15)) / max(len(c), 1)

    def line(self, t):
        """-> (text, fit or None)"""
        if "scan" not in self.got:
            return f"t={t:5.1f}  waiting for the lidar...", None
        try:
            m, o, fit = self.pose("map", "base_link"), self.pose("odom", "base_link"), self.fit()
        except TransformException:
            return f"t={t:5.1f}  waiting for the position...", None
        return (f"t={t:5.1f}  map {m[0]:+.2f} {m[1]:+.2f} {math.degrees(m[2]):+4.0f}  "
                f"fit {fit:4.0%}  odom {o[0]:+.2f} {o[1]:+.2f} {math.degrees(o[2]):+4.0f}  "
                f"cmd v={self.got['cmd'][0]:+.2f} w={self.got['cmd'][1]:+.2f}"), fit


def main():
    rclpy.init()
    node = rclpy.create_node("nav_watch")
    w = Watcher(node)
    out = ROOT / "log" / "nav_watch.txt"
    out.parent.mkdir(exist_ok=True)
    start, last = time.monotonic(), 0.0
    with open(out, "w") as f:
        try:
            while rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
                now = time.monotonic() - start
                if now - last < 0.5:
                    continue
                last = now
                line, _ = w.line(now)
                print(line, flush=True)
                print(line, file=f, flush=True)
        except KeyboardInterrupt:
            pass
    print(f"\nsaved {out}")


if __name__ == "__main__":
    main()

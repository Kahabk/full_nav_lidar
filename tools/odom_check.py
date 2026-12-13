"""Does the lidar odometry (rf2o) measure turns and moves correctly?
    python3 tools/odom_check.py      (with mapping or navigation running)
Compares what rf2o says with where the live scan really fits on maps/home."""
import math
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

MAPS = Path(__file__).resolve().parent.parent / "maps"
meta = yaml.safe_load((MAPS / "home.yaml").read_text())
img = cv2.imread(str(MAPS / "home.pgm"), cv2.IMREAD_GRAYSCALE)
H, W = img.shape
RES, (OX, OY) = meta["resolution"], meta["origin"][:2]
HIT = np.exp(-(cv2.distanceTransform((img >= 100).astype(np.uint8), cv2.DIST_L2, 5) * RES / 0.1) ** 2)


def score(pts, x, y, a):
    """How well the scan fits the map (0..1) for each robot position x[i], y[i] facing a."""
    q = pts @ np.array([[math.cos(a), math.sin(a)], [-math.sin(a), math.cos(a)]])
    c = ((x[:, None] + q[:, 0] - OX) / RES).astype(int)
    r = H - 1 - ((y[:, None] + q[:, 1] - OY) / RES).astype(int)
    ok = (c >= 0) & (c < W) & (r >= 0) & (r < H)
    return (HIT[np.where(ok, r, 0), np.where(ok, c, 0)] * ok).mean(1)


def locate(pts):
    """Search the whole map: -> (x, y, yaw, score)."""
    free = cv2.distanceTransform((img >= 250).astype(np.uint8), cv2.DIST_L2, 5) * RES
    r, c = np.nonzero(free > 0.15)
    r, c = r[::4], c[::4]
    x, y = OX + (c + 0.5) * RES, OY + (H - r - 0.5) * RES
    found = []
    for a in np.radians(range(-180, 180, 3)):
        s = score(pts, x, y, a)
        found += [(s[i], x[i], y[i], a) for i in np.argsort(s)[-3:]]
    best = (0, 0, 0, 0)
    d = np.arange(-0.1, 0.11, 0.025)
    dx, dy = (v.ravel() for v in np.meshgrid(d, d))
    for _, x0, y0, a0 in sorted(found, reverse=True)[:30]:
        for a in a0 + np.radians(np.arange(-3, 3.1, 1)):
            s = score(pts, x0 + dx, y0 + dy, a)
            i = int(s.argmax())
            if s[i] > best[3]:
                best = (x0 + dx[i], y0 + dy[i], a, s[i])
    return best


def main():
    rclpy.init()
    node = rclpy.create_node("odom_check")
    got = {}
    node.create_subscription(LaserScan, "scan", lambda m: got.__setitem__("scan", m), qos_profile_sensor_data)
    turned = [None, 0.0]                                   # last yaw, total turn

    def on_odom(m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if turned[0] is not None:
            turned[1] += math.atan2(math.sin(yaw - turned[0]), math.cos(yaw - turned[0]))
        turned[0] = yaw
        got["odom"] = (p.x, p.y, yaw)

    node.create_subscription(Odometry, "odom_rf2o", on_odom, 10)

    def measure():
        got.clear()
        end = time.monotonic() + 2.0
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        if len(got) < 2:
            raise SystemExit("no /scan or /odom_rf2o: is mapping or navigation running?")
        s = got["scan"]
        r = np.array(s.ranges)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment + math.pi   # lidar faces back
        ok = np.isfinite(r) & (r > 0.15) & (r < 12)
        pts = np.stack([r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])], 1)[::3]
        return locate(pts), got["odom"], turned[1]

    print("measuring, keep the robot still...")
    m0, o0, t0 = measure()
    input("Now turn the robot LEFT about a quarter turn (slowly), stop, then press Enter. ")
    # keep reading the odometry messages that queued up while waiting
    m1, o1, t1 = measure()
    dmap = math.degrees(math.atan2(math.sin(m1[2] - m0[2]), math.cos(m1[2] - m0[2])))
    print(f"map fit before {m0[3]:.0%}, after {m1[3]:.0%} (below 60% = do not trust this test)")
    print(f"turn:  real (lidar on map) {dmap:+.0f} deg    odometry {math.degrees(t1 - t0):+.0f} deg")
    print(f"moved: real {math.hypot(m1[0] - m0[0], m1[1] - m0[1]):.2f} m       "
          f"odometry {math.hypot(o1[0] - o0[0], o1[1] - o0[1]):.2f} m")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

"""Correct part of the saved map with what the lidar sees now (e.g. a door drawn too
narrow because the walls were doubled while mapping).
    python3 tools/fix_map_area.py X0 Y0 X1 Y1     (map metres, with navigation running)
Run tools/set_pose.py first: the robot's position must be right.
Inside the box: a map wall pixel is erased only if laser beams passed THROUGH it
(they hit something farther away), and what the lidar sees is drawn in. Walls the
lidar cannot see from here are kept. The old map is kept as maps/home.pgm.bak-<time>
and the new one is loaded into the running navigation."""
import math
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from nav2_msgs.srv import LoadMap
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

MAPS = Path(__file__).resolve().parent.parent / "maps"


def main():
    if len(sys.argv) != 5:
        raise SystemExit(__doc__)
    x0, y0, x1, y1 = map(float, sys.argv[1:])
    meta = yaml.safe_load((MAPS / "home.yaml").read_text())
    pgm = MAPS / meta["image"]
    img = cv2.imread(str(pgm), cv2.IMREAD_GRAYSCALE)
    H, W = img.shape
    res, (ox, oy) = meta["resolution"], meta["origin"][:2]

    rclpy.init()
    node = rclpy.create_node("fix_map_area")
    tf = Buffer()
    TransformListener(tf, node)
    scans = []
    node.create_subscription(LaserScan, "scan", scans.append, qos_profile_sensor_data)
    end = time.monotonic() + 3.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if len(scans) < 10:
        raise SystemExit("not enough lidar scans")
    frame = scans[-1].header.frame_id
    while not tf.can_transform("map", frame, Time()):
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.spin_once(node, timeout_sec=0.2)
    t = tf.lookup_transform("map", frame, Time()).transform
    q = t.rotation
    lx, ly = t.translation.x, t.translation.y
    la = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    # farthest range seen in each 1-degree direction (map frame), and the hit points
    far = np.zeros(360)
    hx, hy = [], []
    for s in scans[-20:]:
        r = np.array(s.ranges)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment + la
        ok = np.isfinite(r) & (r > 0.1)
        idx = np.round(np.degrees(a[ok])).astype(int) % 360
        np.maximum.at(far, idx, r[ok])
        hx += list(lx + r[ok] * np.cos(a[ok]))
        hy += list(ly + r[ok] * np.sin(a[ok]))
    hx, hy = np.array(hx), np.array(hy)

    def px(x, y):
        return int((x - ox) / res), H - 1 - int((y - oy) / res)

    c0, r1 = px(x0, y0)
    c1, r0 = px(x1, y1)
    new = img.copy()
    erased = 0
    for r in range(max(r0, 0), min(r1 + 1, H)):
        for c in range(max(c0, 0), min(c1 + 1, W)):
            if img[r, c] >= 100:
                continue                                   # not a wall pixel
            wx, wy = ox + (c + 0.5) * res, oy + (H - 1 - r + 0.5) * res
            d = math.hypot(wx - lx, wy - ly)
            k = int(round(math.degrees(math.atan2(wy - ly, wx - lx)))) % 360
            # beams on both sides of this pixel went clearly past it
            if min(far[(k - 1) % 360], far[k], far[(k + 1) % 360]) > d + 0.10:
                new[r, c] = 254
                erased += 1
    drawn = 0
    inside = (hx > x0) & (hx < x1) & (hy > y0) & (hy < y1)
    for x, y in zip(hx[inside], hy[inside]):
        c, r = px(x, y)
        if new[r, c] != 0:
            new[r, c] = 0
            drawn += 1
    print(f"robot lidar at {lx:.2f} {ly:.2f}; erased {erased} wall pixels the lidar sees through, "
          f"drew {drawn} new wall pixels")
    if erased == 0 and drawn == 0:
        print("nothing to change")
        return
    backup = pgm.with_name(pgm.name + time.strftime(".bak-%H%M%S"))
    shutil.copy(pgm, backup)
    cv2.imwrite(str(pgm), new)
    print(f"saved {pgm} (old map: {backup.name})")

    cli = node.create_client(LoadMap, "map_server/load_map")
    if cli.wait_for_service(timeout_sec=5):
        fut = cli.call_async(LoadMap.Request(map_url=str(MAPS / "home.yaml")))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
        ok = fut.result() is not None and fut.result().result == 0
        print("loaded into navigation" if ok else "could not load: restart navigation")
    else:
        print("navigation not running: the new map is used next time")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

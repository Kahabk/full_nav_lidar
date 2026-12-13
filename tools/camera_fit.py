"""Fix the camera's distances by matching it to the lidar (the lidar is the truth).
    python3 tools/camera_fit.py          measure for 15 s and show the best camera tilt
    python3 tools/camera_fit.py --save   ...and write it to calibration/camera.yaml (backup kept)
    python3 tools/camera_fit.py --focal  also fit the focal length (needs walls at several distances)
Needs camera_safety running (navigation.launch.py with the camera on). The robot stands
still, with walls or furniture 0.5-2.5 m in front of it (not only open floor).

How: camera_safety turns the image row where the floor ends into a distance using the
camera tilt. If the tilt is off by a few degrees, every camera obstacle lands too near or
too far. Each camera point is turned back into its pixel, re-projected with other tilts,
and the tilt whose points sit on the lidar's walls wins. Nothing room-specific."""
import math
import shutil
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
import yaml
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "robot_nav"))
from robot_nav.camera import GroundProjector  # noqa: E402

CAL = ROOT / "calibration" / "camera.yaml"
SECONDS = 15.0
NEAR = 0.15          # a camera point within this of a lidar point "matches"


def main():
    cal = yaml.safe_load(CAL.read_text())
    proj = lambda tilt_deg: GroundProjector(cal["camera_height"], math.radians(tilt_deg),  # noqa: E731
                                            cal["focal_px"], cal["cx"], cal["cy"],
                                            cal["camera_x"], cal["camera_y"])
    rclpy.init()
    node = rclpy.create_node("camera_fit")
    tfb = Buffer()
    TransformListener(tfb, node)
    state = dict(scan=None, pairs=[])

    def on_scan(m):
        try:
            t = tfb.lookup_transform("base_link", m.header.frame_id, Time())
        except Exception:
            return
        a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
        r = np.asarray(m.ranges)
        ok = np.isfinite(r) & (r > m.range_min) & (r < 4.0)
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        x, y = r[ok] * np.cos(a[ok] + yaw), r[ok] * np.sin(a[ok] + yaw)
        state["scan"] = np.c_[x + t.transform.translation.x, y + t.transform.translation.y]

    def on_cam(m):
        if state["scan"] is None:
            return
        if "used" not in state:                        # the tilt the running node really uses
            try:
                q = tfb.lookup_transform("base_link", "camera_link", Time()).transform.rotation
            except Exception:
                return
            state["used"] = math.degrees(2 * math.atan2(q.y, q.w))
            state["proj"] = proj(state["used"])
        p = np.array([[q[0], q[1]] for q in point_cloud2.read_points(m, ("x", "y"), skip_nans=True)])
        if len(p):
            u, v = state["proj"].to_pixel(p[:, 0], p[:, 1])     # back to the pixels it came from
            state["pairs"].append((u, v, state["scan"].copy()))

    node.create_subscription(LaserScan, "scan", on_scan, 5)
    node.create_subscription(PointCloud2, "camera_safety/obstacles", on_cam, 5)
    print(f"listening {SECONDS:.0f} s: keep the robot still, facing walls or furniture...")
    end = time.time() + SECONDS
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()
    if len(state["pairs"]) < 5:
        raise SystemExit("got almost no camera points: is camera_safety running "
                         "(navigation.launch.py camera:=true)? is something in front of the robot?")

    # distance field of everything the lidar saw (the robot stands still), 2 cm cells
    scan = np.concatenate([q[2] for q in state["pairs"]])
    G, R = 0.02, 5.0
    grid = np.ones((int(2 * R / G),) * 2, np.uint8)
    ij = ((scan + R) / G).astype(int)
    ok = (ij >= 0).all(1) & (ij < grid.shape[0]).all(1)
    grid[ij[ok, 1], ij[ok, 0]] = 0
    field = cv2.distanceTransform(grid, cv2.DIST_L2, 5) * G
    u = np.concatenate([q[0] for q in state["pairs"]])
    v = np.concatenate([q[1] for q in state["pairs"]])
    good = np.isfinite(u) & np.isfinite(v)
    u, v = u[good], v[good]

    def score(tilt, focal):
        pr = GroundProjector(cal["camera_height"], math.radians(tilt), focal, cal["cx"], cal["cy"],
                             cal["camera_x"], cal["camera_y"])
        x, y = pr.to_ground(u, v)
        d = np.full(len(u), 1.0)                       # ray above the horizon = 1 m wrong
        ij = np.c_[(x + R) / G, (y + R) / G]
        ok = np.isfinite(ij).all(1) & (ij >= 0).all(1) & (ij < grid.shape[0]).all(1)
        ij = ij[ok].astype(int)
        d[ok] = np.minimum(field[ij[:, 1], ij[:, 0]], 1.0)
        return float(np.median(d)), float(np.mean(d < NEAR)), len(d)

    t0, f0 = state["used"], cal["focal_px"]
    if abs(t0 - cal["tilt_deg"]) > 0.05:
        print(f"note: the camera node uses tilt {t0:.2f}, the file says {cal['tilt_deg']:.2f} "
              "(restart navigation to load the file)")
    med0, hit0, n = score(t0, f0)
    res = [(score(t, f), t, f) for t in np.arange(t0 - 20, t0 + 10.01, 0.25)
           for f in np.arange(0.7 * f0, 1.5 * f0, 0.02 * f0)]
    tilt_only = min((r for r in res if abs(r[2] - f0) < 0.01 * f0), key=lambda r: r[0][0])
    # focal only with --focal: from one view tilt and focal trade off, so it is not stable
    (med, hit, _), best, focal = (min(res, key=lambda r: (r[0][0], -r[0][1]))
                                  if "--focal" in sys.argv else tilt_only)
    print(f"{len(state['pairs'])} camera frames, {n} points")
    print(f"now : tilt {t0:.2f} deg, focal {f0:.0f} px -> camera points {med0 * 100:.0f} cm from "
          f"the lidar (median), {hit0:.0%} within {NEAR * 100:.0f} cm")
    print(f"tilt only: tilt {tilt_only[1]:.2f} -> {tilt_only[0][0] * 100:.0f} cm, {tilt_only[0][1]:.0%}")
    print(f"best: tilt {best:.2f} deg, focal {focal:.0f} px -> {med * 100:.0f} cm, "
          f"{hit:.0%} within {NEAR * 100:.0f} cm")
    if hit < 0.4:
        print("the camera and lidar still disagree a lot: face a plain wall 1-2 m away and run again")
        return
    if "--save" in sys.argv:
        bak = CAL.with_suffix(f".yaml.bak-{time.strftime('%H%M%S')}")
        shutil.copy(CAL, bak)
        cal["tilt_deg"], cal["focal_px"] = round(float(best), 2), round(float(focal), 1)
        CAL.write_text(yaml.safe_dump(cal, sort_keys=False))
        print(f"saved tilt {best:.2f} focal {focal:.0f} to {CAL} (old one in {bak.name}). Restart navigation to use it.")
    else:
        print("add --save to write it")


if __name__ == "__main__":
    main()

"""Measure the camera tilt and focal length with a tape measure (no protractor).

1. Put 3 or more small marks (tape, coins) on the floor STRAIGHT AHEAD of the camera.
   Measure each distance from the floor point directly below the camera lens.
2. Run with those distances, nearest first:
       ros2 run robot_nav camera_calibrate 0.8 1.2 2.0
3. Click each mark in the window in the same order (bottom edge of the mark).
   The result and distance lines appear: check them against the tape.
   s = save   r = redo clicks   q = quit
Saves <project>/calibration/camera.yaml (used by camera_safety)."""
import math
import os
import sys
import time

import cv2
import yaml
from ament_index_python.packages import get_package_share_directory

from robot_nav.camera import (CALIB_FILE, CameraThread, GroundProjector, draw_grid,
                              solve_tilt_focal)

CAMERA_HEIGHT = 0.64            # m: 24 in + 3 cm, measured by the user
CAMERA_X = 0.19                 # m in front of the wheel axle: ASSUMED front edge (15 in / 2)


def main():
    dists = [float(a) for a in sys.argv[1:] if not a.startswith("-")]
    if len(dists) < 3:
        raise SystemExit(__doc__)
    cfg_path = os.path.join(get_package_share_directory("robot_nav"), "config", "camera.yaml")
    with open(cfg_path) as f:
        cfg = yaml.safe_load(f)["camera_safety"]["ros__parameters"]
    w, h = cfg["width"], cfg["height_px"]
    cam = CameraThread(cfg["device"], cfg["capture_width"], cfg["capture_height"], w, h)

    clicks, result = [], None
    win = "camera calibration"
    cv2.namedWindow(win)
    cv2.setMouseCallback(win, lambda ev, x, y, *_: clicks.append((x, y))
                         if ev == cv2.EVENT_LBUTTONDOWN and len(clicks) < len(dists) else None)
    end = time.monotonic() + 5
    while cam.latest()[0] is None:
        if time.monotonic() > end:
            raise SystemExit(f"no frames from {cfg['device']}")
        time.sleep(0.05)

    while True:
        frame, _ = cam.latest()
        img = frame.copy()
        cv2.line(img, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)       # marks go on this line
        for i, (x, y) in enumerate(clicks):
            cv2.circle(img, (x, y), 5, (0, 0, 255), 2)
            cv2.putText(img, f"{dists[i]} m", (x + 7, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1)
        if result is None and len(clicks) == len(dists):
            tilt, focal, rms = solve_tilt_focal(CAMERA_HEIGHT, h / 2, [c[1] for c in clicks], dists)
            result = dict(tilt_deg=round(math.degrees(tilt), 2), focal_px=round(focal, 1),
                          cx=w / 2, cy=h / 2, width=w, height_px=h, camera_height=CAMERA_HEIGHT,
                          camera_x=CAMERA_X, camera_y=0.0, rms_px=round(rms, 2))
            hfov = math.degrees(2 * math.atan(w / 2 / focal))
            print(f"tilt {result['tilt_deg']} deg down, focal {focal:.0f} px "
                  f"(horizontal FOV {hfov:.0f} deg), fit error {rms:.1f} px")
            if rms > 4:
                print("fit error is large: re-measure or click more carefully (r)")
        if result:
            proj = GroundProjector(CAMERA_HEIGHT, math.radians(result["tilt_deg"]),
                                   result["focal_px"], w / 2, h / 2, CAMERA_X)
            draw_grid(img, proj)
            msg = f"tilt {result['tilt_deg']} deg  err {result['rms_px']} px   s=save r=redo q=quit"
        else:
            msg = f"click mark at {dists[len(clicks)]} m   (r=redo q=quit)"
        cv2.putText(img, msg, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
        cv2.putText(img, msg, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        cv2.imshow(win, img)
        key = cv2.waitKey(30) & 0xFF
        if key == ord("r"):
            clicks.clear()
            result = None
        elif key == ord("s") and result:
            os.makedirs(os.path.dirname(CALIB_FILE), exist_ok=True)
            with open(CALIB_FILE, "w") as f:
                yaml.safe_dump(result, f, sort_keys=False)
            print(f"saved {CALIB_FILE}")
        elif key == ord("q") or cv2.getWindowProperty(win, cv2.WND_PROP_VISIBLE) < 1:
            break
    cam.stop()
    cv2.destroyAllWindows()

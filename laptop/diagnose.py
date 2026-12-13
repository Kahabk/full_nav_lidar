"""Headless check of what the robot sees and decides. No motors are used.
    python diagnose.py [--camera N] [--frames 40]
Prints per-frame decisions and saves diagnose.png:
    left = camera, middle = floor-mask layers (why each pixel is floor or not),
    right = what the planner uses (green safe area, blue line = heading)."""
import argparse
import time

import cv2
import numpy as np

import config
import planner
from controller import Controller
from main import DarkDetector, open_camera
from perception import FloorSegmenter


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=config.CAMERA_INDEX)
    ap.add_argument("--frames", type=int, default=40)
    args = ap.parse_args()

    cap = open_camera(args.camera)
    if not cap.isOpened():
        raise SystemExit(f"cannot open camera {args.camera}")
    aw, ah = cap.get(cv2.CAP_PROP_FRAME_WIDTH), cap.get(cv2.CAP_PROP_FRAME_HEIGHT)
    config.FRAME_H = int(round(config.FRAME_W * ah / aw / 2) * 2)
    config.MODEL_INPUT_H = max(32, int(round(config.MODEL_INPUT_W * ah / aw / 32)) * 32)
    print(f"[camera] {args.camera}: {int(aw)}x{int(ah)}")
    for _ in range(10):                       # let exposure settle
        cap.read()

    seg, pl, ctrl, dark_det = FloorSegmenter(), planner.Planner(), Controller(), DarkDetector()
    margin = max(1, int(round(config.DANGER_MARGIN_FRAC * config.FRAME_W)))
    dil = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * margin + 1,) * 2)
    t0 = time.time()
    for i in range(args.frames):
        ok, f = cap.read()
        if not ok:
            raise SystemExit("camera read failed")
        f = cv2.resize(f, (config.FRAME_W, config.FRAME_H))
        floor, danger, wait = seg.segment(f)
        safe_in = cv2.bitwise_and(floor, cv2.bitwise_not(cv2.dilate(danger, dil)))
        p = pl.plan(safe_in)
        l, r = ctrl.command(p, wait, False, dark_det.update(f))
        d = seg.debug
        print(f"{i:2d} floor={np.mean(floor > 0):4.0%} (+colour {np.mean(d['color_floor']):3.0%}, "
              f"objects {np.mean(d['anomaly']):3.0%}, colours {d['n_colors']}) "
              f"clear={p['clearance']:.2f} path={p['path_clearance']:.2f} blocked={p['blocked']!s:5} "
              f"ang={p['angle_deg']:+3.0f} -> {ctrl.state:7s} L={l:+.2f} R={r:+.2f}")
    print(f"pipeline: {args.frames / (time.time() - t0):.1f} fps")

    plan_vis = f.copy()
    plan_vis[p["safe"] > 0] = (0.5 * plan_vis[p["safe"] > 0] + [0, 127, 0]).astype(np.uint8)
    h, w = plan_vis.shape[:2]
    if p["target_x"] is not None:
        cv2.line(plan_vis, (w // 2, h - 5), (int(p["target_x"]), h // 2), (255, 0, 0), 2)
    cv2.imwrite("diagnose.png", np.hstack([f, seg.debug_image(f, floor, danger), plan_vis]))
    print("saved diagnose.png  (middle: green=model floor, cyan=colour-added floor, "
          "magenta=object on floor, red=obstacle, blue=wall, yellow=person/stairs)")


if __name__ == "__main__":
    main()

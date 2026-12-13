"""Camera capture (background thread) and pinhole camera -> floor projection.

Frames: base_link x forward, y left, z up, origin on the floor midway between the
wheels. The camera sits at (cam_x, cam_y, height), looks straight ahead, tilted
down by `tilt` (no roll, no yaw)."""
import math
import os
import threading
import time

import cv2
import numpy as np
import yaml

from robot_nav import PROJECT_DIR

CALIB_FILE = os.path.join(PROJECT_DIR, "calibration", "camera.yaml")


def open_camera(device, cap_w, cap_h):
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cap_w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cap_h)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    return cap


class CameraThread:
    """Keeps only the newest frame. `latest()` -> (frame, age_seconds)."""

    def __init__(self, device, cap_w, cap_h, out_w, out_h):
        self.args = (device, cap_w, cap_h)
        self.size = (out_w, out_h)
        self.frame, self.stamp = None, 0.0
        self.lock = threading.Lock()
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        while self.running:
            cap = open_camera(*self.args)
            while self.running and cap.isOpened():
                ok, f = cap.read()
                if not ok:
                    break
                f = cv2.resize(f, self.size, interpolation=cv2.INTER_AREA)
                with self.lock:
                    self.frame, self.stamp = f, time.monotonic()
            cap.release()
            time.sleep(1.0)                  # unplugged or failed: retry

    def latest(self):
        with self.lock:
            return self.frame, time.monotonic() - self.stamp

    def stop(self):
        """Stop and wait, so the capture isn't torn down mid-read at interpreter exit."""
        self.running = False
        self.thread.join(timeout=3.0)


class GroundProjector:
    def __init__(self, height, tilt_rad, focal, cx, cy, cam_x=0.0, cam_y=0.0):
        self.h, self.t, self.f = height, tilt_rad, focal
        self.cx, self.cy, self.cam_x, self.cam_y = cx, cy, cam_x, cam_y
        self.c, self.s = math.cos(tilt_rad), math.sin(tilt_rad)

    def to_ground(self, u, v):
        """Pixels -> floor points (x, y) in base_link; NaN where the ray misses the floor."""
        u, v = np.asarray(u, float), np.asarray(v, float)
        dy = -(u - self.cx) / self.f
        dz = -(v - self.cy) / self.f
        xw = self.c + self.s * dz
        zw = -self.s + self.c * dz
        with np.errstate(divide="ignore", invalid="ignore"):
            t = np.where(zw < -1e-6, self.h / -zw, np.nan)
        return self.cam_x + t * xw, self.cam_y + t * dy

    def to_pixel(self, x, y):
        """Floor points in base_link -> pixels (u, v); NaN if behind the camera."""
        px = np.asarray(x, float) - self.cam_x
        py = np.asarray(y, float) - self.cam_y
        pz = -self.h
        fwd = self.c * px - self.s * pz
        up = self.s * px + self.c * pz
        with np.errstate(divide="ignore", invalid="ignore"):
            fwd = np.where(fwd > 1e-6, fwd, np.nan)
            return self.cx - self.f * py / fwd, self.cy - self.f * up / fwd

    def row_at_distance(self, dist):
        """Image row of the floor `dist` m straight ahead of the camera."""
        return self.cy + self.f * math.tan(math.atan2(self.h, dist) - self.t)


def draw_grid(img, proj):
    """Yellow lines on the floor every 0.5 m (distance in front of the camera)."""
    for d in (0.5, 1.0, 1.5, 2.0, 2.5):
        us, vs = proj.to_pixel(np.full(41, proj.cam_x + d), np.linspace(-1.5, 1.5, 41))
        pts = np.stack([us, vs], 1)
        pts = pts[np.isfinite(pts).all(1)].astype(np.int32)
        cv2.polylines(img, [pts], False, (0, 255, 255), 1, cv2.LINE_AA)
        if len(pts):
            p = pts[np.argmin(np.abs(pts[:, 0] - img.shape[1] // 2))]
            cv2.putText(img, f"{d:.1f} m", (int(p[0]) + 4, int(p[1]) - 3),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)


def load_calibration(path=CALIB_FILE):
    if not os.path.exists(path):
        raise SystemExit(f"no camera calibration at {path}\n"
                         "run: ros2 run robot_nav camera_calibrate 0.8 1.2 2.0")
    with open(path) as f:
        return yaml.safe_load(f)


def solve_tilt_focal(height, cy, rows, dists):
    """Least-squares (tilt, focal) from floor marks straight ahead: row v_i seen at
    floor distance d_i from the point below the camera. Needs >= 3 marks to be unique."""
    rows, dists = np.asarray(rows, float), np.asarray(dists, float)
    alpha = np.arctan2(height, dists)                       # angle below horizontal
    tilts = np.radians(np.arange(0.0, 75.0, 0.05))[:, None, None]
    focals = np.arange(150.0, 2500.0, 1.0)[None, :, None]
    ang = alpha[None, None, :] - tilts
    pred = cy + focals * np.tan(np.clip(ang, -1.5, 1.5))
    err = np.sqrt(np.mean((pred - rows) ** 2, axis=2))
    i, j = np.unravel_index(np.argmin(err), err.shape)
    return float(tilts[i, 0, 0]), float(focals[0, j, 0]), float(err[i, j])

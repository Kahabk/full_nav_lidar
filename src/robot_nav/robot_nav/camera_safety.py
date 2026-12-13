"""Camera safety: floor segmentation -> obstacles on the floor the lidar can't see
(low objects, cables, steps) -> Nav2 costmap, plus a live view.

Uses the tuned floor segmenter from <project>/laptop (perception.py + config.py).
For each image column it finds where the floor ends (the point where an obstacle
touches the floor), projects that pixel onto the ground with the measured camera
height/tilt/focal length, and publishes:
  /camera_safety/obstacles  PointCloud2 (base_link)  obstacle contact points (mark + clear)
  /camera_safety/free       PointCloud2 (base_link)  end of visible floor (clear only)
  /camera_safety/alive      Bool  True per processed frame; False when the feed is lost
                            (the serial bridge stops the robot without it)
  /camera_safety/image      Image  the live view
"""
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool, Header
from tf2_ros import StaticTransformBroadcaster

from robot_nav import PROJECT_DIR
from robot_nav.camera import (CALIB_FILE, CameraThread, GroundProjector, draw_grid,
                              load_calibration)

sys.path.insert(0, os.path.join(PROJECT_DIR, "laptop"))
from perception import FloorSegmenter  # noqa: E402

POINT_Z = 0.05      # m, above the costmap's min_obstacle_height


class CameraSafety(Node):
    def __init__(self):
        super().__init__("camera_safety")
        p = self.declare_parameter
        self.device = p("device", "").value
        self.w = p("width", 640).value
        self.h = p("height_px", 360).value
        self.max_range = p("max_range", 2.5).value
        self.step = p("column_step", 4).value
        self.ignore_bottom = p("ignore_bottom_px", 0).value
        self.lost_timeout = p("lost_timeout", 0.5).value
        self.show = p("show_window", True).value
        cap_w, cap_h = p("capture_width", 1280).value, p("capture_height", 720).value

        cal = load_calibration(p("calibration_file", CALIB_FILE).value)
        if (cal["width"], cal["height_px"]) != (self.w, self.h):
            raise SystemExit("calibration was made at another resolution: run camera_calibrate again")
        self.proj = GroundProjector(cal["camera_height"], math.radians(cal["tilt_deg"]),
                                    cal["focal_px"], cal["cx"], cal["cy"],
                                    cal["camera_x"], cal["camera_y"])
        self.get_logger().info(
            f"camera height {cal['camera_height']} m, tilt {cal['tilt_deg']} deg, "
            f"focal {cal['focal_px']} px, x {cal['camera_x']} m")

        v_lim = self.proj.row_at_distance(self.max_range)
        self.v_top = int(np.clip(math.ceil(v_lim), 0, self.h - 1))
        self.v_bot = self.h - 1 - self.ignore_bottom
        self.cols = np.arange(self.step // 2, self.w, self.step)

        self.pub_obs = self.create_publisher(PointCloud2, "camera_safety/obstacles", 2)
        self.pub_free = self.create_publisher(PointCloud2, "camera_safety/free", 2)
        self.pub_alive = self.create_publisher(Bool, "camera_safety/alive", 2)
        self.pub_img = self.create_publisher(Image, "camera_safety/image", 2)
        self.publish_camera_tf(cal)

        self.seg = FloorSegmenter()
        self.cam = CameraThread(self.device, cap_w, cap_h, self.w, self.h)
        self.last_stamp = None
        self.lost = False
        self.fps = 0.0

    def publish_camera_tf(self, cal):
        self.tf = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = "base_link", "camera_link"
        t.transform.translation.x = float(cal["camera_x"])
        t.transform.translation.y = float(cal["camera_y"])
        t.transform.translation.z = float(cal["camera_height"])
        tilt = math.radians(cal["tilt_deg"])            # +pitch = nose down
        t.transform.rotation.y, t.transform.rotation.w = math.sin(tilt / 2), math.cos(tilt / 2)
        self.tf.sendTransform(t)

    # ------------------------------------------------------------------
    def floor_contacts(self, floor_mask):
        """Per checked column: (u, v, hit). v = first non-floor row going up from the
        bottom (an obstacle's floor contact) or the max-range row if all floor."""
        sub = floor_mask[self.v_top:self.v_bot + 1, self.cols] == 0
        rev = sub[::-1]
        hit = rev.any(axis=0)
        v = np.where(hit, self.v_bot - rev.argmax(axis=0), self.v_top)
        return self.cols, v, hit

    def cloud(self, xs, ys):
        header = Header(frame_id="base_link", stamp=self.get_clock().now().to_msg())
        ok = np.isfinite(xs) & np.isfinite(ys)
        pts = np.stack([xs[ok], ys[ok], np.full(ok.sum(), POINT_Z)], 1).astype(np.float32)
        return point_cloud2.create_cloud_xyz32(header, pts.tolist())

    def image_msg(self, img):
        msg = Image(header=Header(frame_id="camera_link", stamp=self.get_clock().now().to_msg()),
                    height=img.shape[0], width=img.shape[1], encoding="bgr8",
                    is_bigendian=0, step=img.shape[1] * 3)
        msg.data = img.tobytes()
        return msg

    # ------------------------------------------------------------------
    def step_once(self):
        frame, age = self.cam.latest()
        if frame is None or age > self.lost_timeout:
            if frame is None:
                self.get_logger().info("waiting for the camera...", throttle_duration_sec=5.0)
            elif not self.lost:
                self.get_logger().error("CAMERA FEED LOST -> robot stops")
            self.lost = frame is not None
            self.pub_alive.publish(Bool(data=False))
            self.show_view(self.lost_view(frame))
            time.sleep(0.05)
            return
        stamp = time.monotonic() - age
        if stamp == self.last_stamp:
            time.sleep(0.003)
            return
        if self.lost:
            self.get_logger().info("camera feed back")
        self.lost = False
        t0 = time.monotonic()
        self.last_stamp = stamp

        floor, danger, _ = self.seg.segment(frame)
        u, v, hit = self.floor_contacts(floor)
        gx, gy = self.proj.to_ground(u, v + 0.5)
        self.pub_obs.publish(self.cloud(gx[hit], gy[hit]))
        self.pub_free.publish(self.cloud(gx[~hit], gy[~hit]))
        self.pub_alive.publish(Bool(data=True))

        dt = time.monotonic() - t0
        self.fps = 0.9 * self.fps + 0.1 / max(dt, 1e-3)
        view = self.seg.labeled_view(frame, floor, danger)
        draw_grid(view, self.proj)
        cv2.line(view, (0, self.v_top), (self.w, self.v_top), (255, 255, 255), 1)
        for uu, vv in zip(u[hit], v[hit]):
            cv2.circle(view, (int(uu), int(vv)), 3, (0, 0, 255), -1)
        near = np.nanmin(np.hypot(gx[hit], gy[hit])) if hit.any() else float("nan")
        text = f"{self.fps:4.0f} fps   obstacle points {int(hit.sum())}   nearest {near:.2f} m"
        cv2.putText(view, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
        cv2.putText(view, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        self.show_view(view)

    def lost_view(self, frame):
        img = np.zeros((self.h, self.w, 3), np.uint8) if frame is None else frame // 3
        cv2.putText(img, "CAMERA LOST - ROBOT STOPPED", (30, self.h // 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
        return img

    def show_view(self, img):
        self.pub_img.publish(self.image_msg(img))
        if self.show:
            cv2.imshow("camera safety", img)
            cv2.waitKey(1)


def main():
    # Ctrl+C as a plain KeyboardInterrupt: rclpy's own handler would invalidate the
    # context while a frame is still being published
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = CameraSafety()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.0)
            node.step_once()
    except KeyboardInterrupt:
        pass
    finally:
        node.cam.stop()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()

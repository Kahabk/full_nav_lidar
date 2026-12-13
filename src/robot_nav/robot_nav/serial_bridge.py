"""/cmd_vel -> ESP32 over USB serial ("M <left> <right>" / "S").

Wheel values are fractions (-1..1) of each wheel's hand-tuned max PWM; the
ESP32 sketch owns the per-motor PWM calibration, this node never changes it.
"""
import glob
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool


def twist_to_wheels(v, w, track_width, max_wheel_speed):
    """Differential drive. Scales both wheels together if one exceeds 1, so the
    arc radius (v / w) is kept: small w = wide arc, large w = tight arc."""
    left = (v - w * track_width / 2.0) / max_wheel_speed
    right = (v + w * track_width / 2.0) / max_wheel_speed
    peak = max(abs(left), abs(right), 1.0)
    return left / peak, right / peak


def lift(f, floor_min):
    """Moving wheel: spread 0..1 over floor_min..1, the range where that motor actually
    moves the robot on the floor. 0 stays 0, 1 stays 1 (= the tuned max PWM)."""
    if abs(f) < 0.02:
        return 0.0
    return (floor_min + abs(f) * (1.0 - floor_min)) * (1 if f > 0 else -1)


def ramp(cur, target, dt, accel, decel):
    slowing = cur * target < 0 or abs(target) < abs(cur)
    step = (decel if slowing else accel) * dt
    return cur + max(-step, min(step, target - cur))


class SerialBridge(Node):
    def __init__(self):
        super().__init__("serial_bridge")
        p = self.declare_parameter
        self.port = p("port", "").value
        self.baud = p("baud", 115200).value
        self.track = p("track_width", 0.31).value
        self.vmax = p("max_wheel_speed", 0.30).value
        self.accel = p("accel", 4.0).value
        self.decel = p("decel", 8.0).value
        self.timeout = p("cmd_timeout", 0.3).value
        self.inv_l = p("invert_left", False).value
        self.inv_r = p("invert_right", False).value
        self.min_l = p("floor_min_left", 0.0).value
        self.min_r = p("floor_min_right", 0.0).value
        self.min_spin = p("floor_min_spin", 0.0).value
        self.verbose = p("verbose", False).value
        # with the camera safety node running: no "alive" for this long = stop
        self.cam_watchdog = p("camera_watchdog", False).value
        self.cam_timeout = p("camera_timeout", 0.5).value
        rate = p("rate", 50.0).value

        self.ser = None
        self.next_open = 0.0
        self.target = (0.0, 0.0)
        self.cur = [0.0, 0.0]
        self.last_cmd = -1e9
        self.stopped = True
        self.last_t = time.monotonic()

        if not self.port:
            found = "\n  ".join(sorted(glob.glob("/dev/serial/by-id/*"))) or "(none)"
            raise SystemExit(f"Set the 'port' parameter to the ESP32. Serial devices:\n  {found}")
        self.cam_alive_t = -1e9
        self.cam_ok = False
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        if self.cam_watchdog:
            self.create_subscription(Bool, "camera_safety/alive", self.on_cam, 10)
        self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(
            f"track={self.track} m, max_wheel_speed={self.vmax} m/s, timeout={self.timeout} s, "
            f"camera watchdog {'ON' if self.cam_watchdog else 'off'}")

    # ---------------------------------------------------------------- serial
    def open(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=0.05)
        except serial.SerialException as e:
            self.get_logger().warn(f"cannot open {self.port}: {e}", throttle_duration_sec=5.0)
            self.next_open = time.monotonic() + 1.0
            return
        time.sleep(2.0)                     # the ESP32 resets when the port opens
        banner = self.ser.read(self.ser.in_waiting or 1).decode(errors="replace").strip()
        self.get_logger().info(f"opened {self.port} ({banner or 'no banner'})")
        self.cur = [0.0, 0.0]
        self.stopped = False                # make sure the first thing sent is a stop
        self.hard_stop()

    def write(self, line):
        try:
            self.ser.write((line + "\n").encode())
            self.ser.reset_input_buffer()
        except (serial.SerialException, OSError) as e:
            self.get_logger().error(f"serial lost: {e}")
            self.close()
            return
        if self.verbose:
            self.get_logger().info(f"-> {line}")

    def close(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None
        self.next_open = time.monotonic() + 1.0

    def hard_stop(self):
        self.cur = [0.0, 0.0]
        self.target = (0.0, 0.0)
        if self.ser and not self.stopped:
            self.write("S")
        self.stopped = True

    # ---------------------------------------------------------------- ROS
    def on_cmd(self, msg):
        self.target = twist_to_wheels(msg.linear.x, msg.angular.z, self.track, self.vmax)
        self.last_cmd = time.monotonic()

    def on_cam(self, msg):
        if msg.data:
            self.cam_alive_t = time.monotonic()
        self.cam_ok = msg.data

    def tick(self):
        now = time.monotonic()
        dt, self.last_t = now - self.last_t, now
        if self.ser is None:
            if now >= self.next_open:
                self.open()
            return

        if self.cam_watchdog and (not self.cam_ok or now - self.cam_alive_t > self.cam_timeout):
            if not self.stopped:
                self.get_logger().error("camera feed lost -> stop")
            self.get_logger().warn("waiting for camera, motors held stopped",
                                   throttle_duration_sec=5.0)
            self.hard_stop()
            return

        if now - self.last_cmd > self.timeout:
            if not self.stopped:
                self.get_logger().info("no /cmd_vel -> stop")
            self.hard_stop()
            return

        for i in (0, 1):
            self.cur[i] = ramp(self.cur[i], self.target[i], dt, self.accel, self.decel)
        # opposite directions = in-place spin: the ESP32 uses the TURN max PWM there
        spin = self.cur[0] * self.cur[1] < 0 and min(abs(self.cur[0]), abs(self.cur[1])) >= 0.02
        left = lift(self.cur[0], self.min_spin if spin else self.min_l)
        right = lift(self.cur[1], self.min_spin if spin else self.min_r)
        left = -left if self.inv_l else left
        right = -right if self.inv_r else right
        self.write(f"M {left:.3f} {right:.3f}")
        self.stopped = False

    def shutdown(self):
        self.stopped = False
        self.hard_stop()
        self.close()


def main():
    rclpy.init()
    node = SerialBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()

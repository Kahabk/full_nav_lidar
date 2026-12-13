"""Get the robot out of a tight spot using only the live lidar (when Nav2 is stuck).
    python3 tools/unstick.py [distance_m]      (default 0.3)
Looks all round for the direction with the most free room for the whole body, then:
straight ahead or behind -> drives/reverses that way; sideways -> turns towards it first
(only if there is room to turn) and drives. Stops at once if anything comes within 1 cm
of the body. Nav2 must be idle (go.py takes care of that). Ctrl+C stops the robot."""
import math
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

HALF_LEN, HALF_W = 0.19, 0.324      # robot body (nav2_params.yaml footprint)
TURN_R = math.hypot(HALF_LEN, HALF_W) + 0.02   # room needed to turn on the spot
LASER_YAW = math.pi
MARGIN = 0.01
SPEED = 0.12


def free_along(x, y, t):
    """How far the body can move in direction t (robot frame) before touching anything."""
    u = x * math.cos(t) + y * math.sin(t)
    v = -x * math.sin(t) + y * math.cos(t)
    half_len = abs(HALF_LEN * math.cos(t)) + abs(HALF_W * math.sin(t))   # body extent that way
    half_w = abs(HALF_LEN * math.sin(t)) + abs(HALF_W * math.cos(t))
    m = (np.abs(v) < half_w + 0.03) & (u > half_len - 0.05)
    return float(np.min(u[m] - half_len, initial=2.0))


def main():
    dist = float(sys.argv[1]) if len(sys.argv) > 1 else 0.3
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node("unstick")
    got = {}
    node.create_subscription(LaserScan, "scan", lambda m: got.__setitem__("scan", m),
                             qos_profile_sensor_data)
    node.create_subscription(Odometry, "odom_rf2o", lambda m: got.__setitem__(
        "odom", (m.pose.pose.position.x, m.pose.pose.position.y)), 10)
    pub = node.create_publisher(Twist, "cmd_vel", 10)

    def send(v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        pub.publish(msg)

    def points():
        s = got["scan"]
        r = np.array(s.ranges)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment + LASER_YAW
        ok = np.isfinite(r) & (r > 0.05)
        return r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])

    def stop():
        for _ in range(5):
            send(0.0, 0.0)
            time.sleep(0.05)

    end = time.monotonic() + 5
    while ("scan" not in got or "odom" not in got) and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if "scan" not in got or "odom" not in got:
        raise SystemExit("no /scan or /odom_rf2o: is navigation running?")

    x, y = points()
    room = {deg: free_along(x, y, math.radians(deg)) for deg in range(-180, 180, 15)}
    can_turn = not (np.hypot(x, y) < TURN_R).any()
    straight = {d: f for d, f in room.items() if d in (0, -180)}      # no turning needed
    best_straight = max(straight, key=straight.get)
    best_any = max(room, key=room.get)
    # straight (no turning) if that gives real room; turn only if there is room to turn
    # and the open side is clearly better
    if not can_turn or (straight[best_straight] >= 0.5
                        or straight[best_straight] >= 0.6 * room[best_any]):
        deg = best_straight
    else:
        deg = best_any
    print(f"free room: ahead {room[0]:.2f} m, behind {room[-180]:.2f} m, best {best_any:+d} deg "
          f"{room[best_any]:.2f} m, {'room' if can_turn else 'no room'} to turn -> "
          f"{'forward' if deg == 0 else 'reverse' if deg == -180 else f'turn {deg:+d} deg, then forward'}")
    if room[deg] < 0.05:
        print("no free direction: nothing to do")
        node.destroy_node()
        rclpy.try_shutdown()
        raise SystemExit(1)

    result = "?"
    try:
        if deg not in (0, -180):                           # turn towards the open side (pulses)
            turned, last = 0.0, None
            goal = math.radians(deg)
            t_end = time.monotonic() + 15
            while abs(goal - turned) > 0.25 and time.monotonic() < t_end:
                send(0.0, 0.6 if goal > turned else -0.6)
                time.sleep(0.12)
                send(0.0, 0.0)
                time.sleep(0.35)
                rclpy.spin_once(node, timeout_sec=0.05)
                x2, y2 = points()
                # re-measure: how far has the open direction moved round?
                room2 = {d: free_along(x2, y2, math.radians(d)) for d in range(-180, 180, 15)}
                best2 = max(room2, key=room2.get)
                if abs(best2) <= 15:
                    break
                turned = goal - math.radians(best2)
            deg = 0
        start = got["odom"]
        v = SPEED if deg == 0 else -SPEED
        t_end = time.monotonic() + 10
        while time.monotonic() < t_end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if math.hypot(got["odom"][0] - start[0], got["odom"][1] - start[1]) >= dist:
                result = f"moved {dist:.2f} m {'forward' if v > 0 else 'back'}"
                break
            x, y = points()
            if free_along(x, y, 0.0 if v > 0 else math.pi) < MARGIN:
                result = "stopped: something close"
                break
            send(v, 0.0)
            time.sleep(0.05)
        else:
            result = "time up"
    except KeyboardInterrupt:
        result = "Ctrl+C"
    stop()
    print(result)
    node.destroy_node()
    rclpy.try_shutdown()
    raise SystemExit(0 if result.startswith("moved") else 1)


if __name__ == "__main__":
    main()

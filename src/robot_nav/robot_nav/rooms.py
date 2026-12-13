"""Name rooms on the map and send the robot to them. Rooms: <project>/maps/rooms.yaml

  ros2 run robot_nav rooms add <name>     save where the robot is now (map frame;
                                          works while mapping or navigating)
  ros2 run robot_nav rooms list
  ros2 run robot_nav rooms remove <name>
  ros2 run robot_nav rooms start <name>   tell AMCL the robot is at <name> now
  ros2 run robot_nav rooms go <name>      navigate there (Ctrl+C cancels)
"""
import math
import os
import sys
import time

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

from robot_nav import MAPS_DIR

ROOMS_FILE = os.path.join(MAPS_DIR, "rooms.yaml")


def load():
    if not os.path.exists(ROOMS_FILE):
        return {}
    with open(ROOMS_FILE) as f:
        return yaml.safe_load(f) or {}


def save(rooms):
    os.makedirs(os.path.dirname(ROOMS_FILE), exist_ok=True)
    with open(ROOMS_FILE, "w") as f:
        yaml.safe_dump(rooms, f, sort_keys=True)


def get(rooms, name):
    if name not in rooms:
        raise SystemExit(f"no room '{name}'. Known: {', '.join(sorted(rooms)) or '(none)'}")
    return rooms[name]


def current_pose(node):
    buf = Buffer()
    TransformListener(buf, node)
    end = time.monotonic() + 5.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
        if buf.can_transform("map", "base_link", Time()):
            t = buf.lookup_transform("map", "base_link", Time()).transform
            q = t.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            return {"x": round(t.translation.x, 3), "y": round(t.translation.y, 3),
                    "yaw": round(yaw, 3)}
    raise SystemExit("no map -> base_link transform: is mapping or navigation running?")


def fill_pose(pose, room, stamp):
    pose.header.frame_id = "map"
    pose.header.stamp = stamp
    p = pose.pose.pose if hasattr(pose.pose, "pose") else pose.pose
    p.position.x, p.position.y = float(room["x"]), float(room["y"])
    p.orientation.z = math.sin(room["yaw"] / 2)
    p.orientation.w = math.cos(room["yaw"] / 2)
    return pose


def start(node, room):
    pub = node.create_publisher(PoseWithCovarianceStamped, "initialpose", 1)
    msg = fill_pose(PoseWithCovarianceStamped(), room, node.get_clock().now().to_msg())
    msg.pose.covariance[0] = msg.pose.covariance[7] = 0.1 ** 2
    msg.pose.covariance[35] = 0.15 ** 2
    end = time.monotonic() + 1.5               # give AMCL time to connect
    while time.monotonic() < end:
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.3)


def go(node, name, room):
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    if not client.wait_for_server(timeout_sec=10.0):
        raise SystemExit("Nav2 not running: start navigation.launch.py")
    goal = NavigateToPose.Goal()
    goal.pose = fill_pose(PoseStamped(), room, node.get_clock().now().to_msg())

    def feedback(fb):
        f = fb.feedback
        print(f"\r{name}: {f.distance_remaining:5.2f} m left, "
              f"{Duration.from_msg(f.navigation_time).nanoseconds / 1e9:5.1f} s, "
              f"recoveries {f.number_of_recoveries}   ", end="", flush=True)

    fut = client.send_goal_async(goal, feedback_callback=feedback)
    rclpy.spin_until_future_complete(node, fut)
    handle = fut.result()
    if not handle.accepted:
        raise SystemExit("goal rejected")
    result = handle.get_result_async()
    try:
        rclpy.spin_until_future_complete(node, result)
    except KeyboardInterrupt:
        print("\ncancelling...")
        rclpy.spin_until_future_complete(node, handle.cancel_goal_async(), timeout_sec=5.0)
        return
    status = {4: "ARRIVED", 5: "CANCELED", 6: "FAILED"}.get(result.result().status, "?")
    print(f"\n{name}: {status}")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--ros-args")]
    if not args or args[0] not in ("add", "list", "remove", "start", "go") \
            or (args[0] != "list" and len(args) < 2):
        raise SystemExit(__doc__)
    cmd, name = args[0], " ".join(args[1:])
    rooms = load()

    if cmd == "list":
        for n, r in sorted(rooms.items()):
            print(f"{n:15s} x={r['x']:+.2f}  y={r['y']:+.2f}  yaw={math.degrees(r['yaw']):+.0f} deg")
        print(f"({len(rooms)} rooms in {ROOMS_FILE})")
        return
    if cmd == "remove":
        get(rooms, name)
        del rooms[name]
        save(rooms)
        print(f"removed {name}")
        return

    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node("rooms")
    try:
        if cmd == "add":
            rooms[name] = current_pose(node)
            save(rooms)
            print(f"saved {name}: {rooms[name]}")
        elif cmd == "start":
            start(node, get(rooms, name))
            print(f"initial pose set to {name}")
        elif cmd == "go":
            go(node, name, get(rooms, name))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

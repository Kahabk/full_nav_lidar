"""Drive to a room, but cancel if the robot gets lost.
    python3 tools/go_safe.py hall                  (with navigation running; Ctrl+C cancels)
    python3 tools/go_safe.py door_hall_in door:2.0 hall   (several steps in a row)
`door:<m>` = drive <m> metres straight through a narrow door with tools/pass_door.py.
A room marked `precise: true` in maps/rooms.yaml (a spot lined up in front of a narrow
door) must be reached within 10 cm and 6 deg instead of Nav2's usual 25 cm and 29 deg.
Every half second it checks how much of the lidar scan lies on the map walls.
Below 50 % for 2 s = lost -> the trip is cancelled. Log: log/go_safe.txt"""
import math
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.action import ActionClient

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nav_watch  # noqa: E402  (map, fit check)
import yaml  # noqa: E402

LOST_FIT, LOST_TIME = 0.50, 2.0


def set_tolerance(node, xy, yaw):
    cli = node.create_client(SetParameters, "controller_server/set_parameters")
    if not cli.wait_for_service(timeout_sec=5):
        raise SystemExit("controller_server not found")
    req = SetParameters.Request()
    for name, val in (("general_goal_checker.xy_goal_tolerance", xy),
                      ("general_goal_checker.yaw_goal_tolerance", yaw)):
        req.parameters.append(Parameter(name=name, value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=val)))
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=5)
    if not fut.result() or not all(r.successful for r in fut.result().results):
        raise SystemExit("could not change the goal tolerance")


def drive(node, w, client, name, room, f):
    """One leg. -> True when arrived."""
    set_tolerance(node, *(room.get("tol") or ((0.10, 0.10) if room.get("precise") else (0.25, 0.5))))
    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = "map"
    goal.pose.pose.position.x, goal.pose.pose.position.y = float(room["x"]), float(room["y"])
    goal.pose.pose.orientation.z = math.sin(room["yaw"] / 2)
    goal.pose.pose.orientation.w = math.cos(room["yaw"] / 2)
    fut = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, fut)
    handle = fut.result()
    if not handle.accepted:
        raise SystemExit("goal rejected")
    result = handle.get_result_async()
    bad_since, last, start, why = None, 0.0, time.monotonic(), None
    print(f"--- going to {name}")
    print(f"--- going to {name}", file=f)
    try:
        while not result.done():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if now - last < 0.5:
                continue
            last = now
            line, fit = w.line(now - start)
            print(line, flush=True)
            print(line, file=f, flush=True)
            if fit is not None and fit < LOST_FIT:
                bad_since = bad_since or now
                if now - bad_since > LOST_TIME:
                    why = f"LOST (fit {fit:.0%})"
                    break
            else:
                bad_since = None
    except KeyboardInterrupt:
        why = "Ctrl+C"
    if why:
        print(f"cancelling: {why}", file=f)
        print(f"\ncancelling: {why}")
        c = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, c, timeout_sec=5)
        stop = node.create_publisher(Twist, "cmd_vel", 1)
        for _ in range(5):
            stop.publish(Twist())
            time.sleep(0.05)
        return False
    status = {4: "ARRIVED", 5: "CANCELED", 6: "FAILED"}.get(result.result().status, "?")
    print(f"{name}: {status}")
    print(f"{name}: {status}", file=f)
    return status == "ARRIVED"


def main():
    names = sys.argv[1:] or ["hall"]
    rooms = yaml.safe_load((nav_watch.ROOT / "maps" / "rooms.yaml").read_text())
    for n in names:
        if not n.startswith("door:") and n not in rooms:
            raise SystemExit(f"no room '{n}'. Known: {', '.join(sorted(rooms))}")
    rclpy.init()
    node = rclpy.create_node("go_safe")
    w = nav_watch.Watcher(node)
    client = ActionClient(node, NavigateToPose, "navigate_to_pose")
    if not client.wait_for_server(timeout_sec=10):
        raise SystemExit("Nav2 not running")
    out = nav_watch.ROOT / "log" / "go_safe.txt"
    try:
        with open(out, "w") as f:
            for n in names:
                if n.startswith("door:"):
                    print(f"--- through the door ({n[5:]} m, lidar centring)")
                    if subprocess.run([sys.executable, str(Path(__file__).parent / "pass_door.py"),
                                       n[5:]]).returncode != 0:
                        print("stopped at the door")
                        break
                    continue
                if not drive(node, w, client, n, rooms[n], f):
                    print(f"stopped before {n}")
                    break
            else:
                print(f"\nDONE: reached {names[-1]}")
    finally:
        set_tolerance(node, 0.25, 0.5)        # back to normal
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

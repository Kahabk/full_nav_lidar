"""Save the slam_toolbox map for Nav2 (maps/<name>.yaml/.pgm) and the pose graph
(maps/<name>.posegraph/.data, to continue mapping later), in the project folder.
    ros2 run robot_nav save_map [name]        (default name: home)"""
import os
import subprocess
import sys

import rclpy
from slam_toolbox.srv import SerializePoseGraph

from robot_nav import MAPS_DIR


def main():
    name = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("-") else "home"
    base = os.path.join(MAPS_DIR, name)
    os.makedirs(os.path.dirname(base), exist_ok=True)

    r = subprocess.run(["ros2", "run", "nav2_map_server", "map_saver_cli", "-f", base,
                        "--ros-args", "-p", "save_map_timeout:=10.0"])
    if r.returncode != 0 or not os.path.exists(base + ".yaml"):
        raise SystemExit("map_saver_cli failed: is mapping.launch.py running and /map published?")

    rclpy.init()
    node = rclpy.create_node("save_map")
    cli = node.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
    if cli.wait_for_service(timeout_sec=5.0):
        fut = cli.call_async(SerializePoseGraph.Request(filename=base))
        rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
        ok = fut.result() is not None and fut.result().result == 0
        print(f"pose graph {'saved' if ok else 'NOT saved'}: {base}.posegraph")
    else:
        print("slam_toolbox serialize service not found; pose graph not saved")
    node.destroy_node()
    rclpy.shutdown()
    print(f"map saved: {base}.yaml  {base}.pgm")

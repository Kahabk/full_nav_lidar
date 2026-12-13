"""Launch pieces shared by mapping and navigation: lidar, laser TF, rf2o, serial bridge."""
import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node, SetRemap

ROBOT_CFG = os.path.join(get_package_share_directory("robot_nav"), "config", "robot.yaml")
CAMERA_CFG = os.path.join(get_package_share_directory("robot_nav"), "config", "camera.yaml")
LIDAR_PORT = ("/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_"
              "2a82eb2f8c1df1118824c4e40f0f12f8-if00-port0")
ESP32_PORT = "/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0"


def check_not_running():
    """Two copies share the lidar, motors and topics, and the robot gets lost."""
    found = subprocess.run(["pgrep", "-af", "lib/robot_nav/serial_bridge|lib/sllidar_ros2/sllidar_node"],
                           capture_output=True, text=True).stdout.strip()
    if found:
        raise RuntimeError("mapping or navigation is ALREADY RUNNING. Close it first (Ctrl+C), "
                           "or: pkill -INT -f 'navigation.launch.py|mapping.launch.py'\n" + found)


def robot_base(camera_default="false"):
    """camera: also run camera_safety, and the bridge stops if its feed is lost."""
    check_not_running()
    sllidar = get_package_share_directory("sllidar_ros2")
    rf2o = get_package_share_directory("rf2o_laser_odometry")
    return [
        # by-id names stay the same whatever ttyUSB number Linux gives each device
        DeclareLaunchArgument("lidar_port", default_value=LIDAR_PORT),
        DeclareLaunchArgument("esp32_port", default_value=ESP32_PORT),
        # PLACEHOLDERS until measured: lidar center relative to the point midway
        # between the two wheel contact points (x forward, y left, z up, m; yaw rad)
        DeclareLaunchArgument("lidar_x", default_value="0.0"),
        DeclareLaunchArgument("lidar_y", default_value="0.0"),
        DeclareLaunchArgument("lidar_z", default_value="0.1"),
        # the lidar is mounted backwards: its 0 deg mark faces the robot's rear
        DeclareLaunchArgument("lidar_yaw", default_value="3.14159"),
        # optional: blank the sector behind the robot (person walking behind it).
        # Off by default = full 360 deg scan (the user keeps below the lidar instead).
        # lidar -> /scan_raw -> scan_filter -> /scan (used by rf2o, slam, AMCL, Nav2)
        DeclareLaunchArgument("rear_filter", default_value="false"),
        DeclareLaunchArgument("rear_sector_deg", default_value="90.0"),
        GroupAction([
            SetRemap(src="scan", dst="scan_raw"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(sllidar, "launch", "sllidar_c1_launch.py")),
                launch_arguments={"serial_port": LC("lidar_port"), "frame_id": "laser"}.items()),
        ]),
        Node(package="robot_nav", executable="scan_filter", output="screen",
             parameters=[{"rear_filter": LC("rear_filter"),
                          "rear_sector_deg": LC("rear_sector_deg")}]),
        Node(package="tf2_ros", executable="static_transform_publisher", name="laser_tf",
             arguments=["--x", LC("lidar_x"), "--y", LC("lidar_y"), "--z", LC("lidar_z"),
                        "--yaw", LC("lidar_yaw"),
                        "--frame-id", "base_link", "--child-frame-id", "laser"]),
        IncludeLaunchDescription(  # odom -> base_link, publishes /odom_rf2o
            PythonLaunchDescriptionSource(
                os.path.join(rf2o, "launch", "rf2o_laser_odometry.launch.py"))),
        DeclareLaunchArgument("camera", default_value=camera_default),
        Node(package="robot_nav", executable="serial_bridge", output="screen",
             parameters=[ROBOT_CFG, {"port": LC("esp32_port"), "camera_watchdog": LC("camera")}]),
        Node(package="robot_nav", executable="camera_safety", output="screen",
             parameters=[CAMERA_CFG], condition=IfCondition(LC("camera"))),
    ]

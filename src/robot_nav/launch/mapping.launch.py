"""Manual mapping: lidar, base_link->laser TF, rf2o odometry, slam_toolbox, RViz,
serial bridge and the WASD teleop window. Save with: ros2 run robot_nav save_map"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node 

from robot_nav.launch_common import ROBOT_CFG, robot_base


def generate_launch_description():
    rviz_cfg = os.path.join(get_package_share_directory("nav2_bringup"), "rviz", "nav2_default_view.rviz")
    return LaunchDescription(robot_base() + [
        DeclareLaunchArgument("slam_params", default_value=os.path.join(
            get_package_share_directory("robot_nav"), "config", "slam_params.yaml")),
        DeclareLaunchArgument("teleop", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("slam_toolbox"), "launch", "online_async_launch.py")),
            launch_arguments={"slam_params_file": LC("slam_params"), "use_sim_time": "false"}.items()),
        Node(package="robot_nav", executable="teleop", parameters=[ROBOT_CFG],
             condition=IfCondition(LC("teleop"))),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg],
             condition=IfCondition(LC("rviz"))),
    ])

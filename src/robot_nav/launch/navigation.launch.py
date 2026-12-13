"""Navigate on a saved map: lidar, laser TF, rf2o (odom->base_link), serial bridge,
Nav2 with map_server + AMCL (map->odom), RViz. Send the robot with:
    ros2 run robot_nav rooms go <room>"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

from robot_nav import MAPS_DIR
from robot_nav.launch_common import ROBOT_CFG, robot_base


def generate_launch_description():
    share = get_package_share_directory("robot_nav")
    nav2 = get_package_share_directory("nav2_bringup")
    return LaunchDescription(robot_base(camera_default="true") + [
        DeclareLaunchArgument("map", default_value=os.path.join(MAPS_DIR, "home.yaml")),
        DeclareLaunchArgument("params", default_value=os.path.join(share, "config", "nav2_params.yaml")),
        DeclareLaunchArgument("teleop", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, "launch", "bringup_launch.py")),
            launch_arguments={"map": LC("map"), "params_file": LC("params"),
                              "use_sim_time": "false", "autostart": "true"}.items()),
        Node(package="robot_nav", executable="teleop", parameters=[ROBOT_CFG],
             condition=IfCondition(LC("teleop"))),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(nav2, "rviz", "nav2_default_view.rviz")],
             condition=IfCondition(LC("rviz"))),
    ])

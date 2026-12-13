from glob import glob

from setuptools import setup

package_name = "robot_nav"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "serial_bridge = robot_nav.serial_bridge:main",
            "teleop = robot_nav.teleop:main",
            "calibrate = robot_nav.calibrate:main",
            "save_map = robot_nav.save_map:main",
            "rooms = robot_nav.rooms:main",
            "camera_safety = robot_nav.camera_safety:main",
            "camera_calibrate = robot_nav.camera_calibrate:main",
            "scan_filter = robot_nav.scan_filter:main",
        ],
    },
)

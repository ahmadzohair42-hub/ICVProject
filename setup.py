from glob import glob
import os
from setuptools import setup

package_name = "icv_teleop"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name, f"{package_name}.simulation"],
    package_dir={"": "src"},
    data_files=[
        (
            "share/ament_index/resource_index/packages",
            [f"resource/{package_name}"],
        ),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=[
        "setuptools",
        "PyYAML>=6.0",
    ],
    extras_require={"test": ["pytest"]},
    zip_safe=True,
    maintainer="Ahmad",
    maintainer_email="ahmad@university.edu",
    description="Teleoperation UGV for AgileX Limo Pro using Logitech G923 and ROS 2",
    license="MIT",
    entry_points={
        "console_scripts": [
            f"g923_input_node = {package_name}.g923_input_node:main",
            f"vehicle_controller_node = {package_name}.vehicle_controller_node:main",
            f"robot_status_node = {package_name}.robot_status_node:main",
            f"safety_monitor_node = {package_name}.safety_monitor_node:main",
            f"teleop_dashboard = {package_name}.teleop_dashboard:main",
            f"input_calibration = {package_name}.input_calibration:main",
        ],
    },
)

"""ROS 2 Launch file starting the G923 + Limo Pro Teleoperation UGV pipeline."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    operating_mode_arg = DeclareLaunchArgument(
        "operating_mode",
        default_value="simulation",
        description="Operating mode: 'simulation' (safe default) or 'real_robot'",
    )
    drive_mode_arg = DeclareLaunchArgument(
        "drive_mode",
        default_value="differential",
        description="Limo Pro kinematic mode: 'differential' or 'ackermann'",
    )
    sim_scenario_arg = DeclareLaunchArgument(
        "sim_scenario",
        default_value="slalom",
        description="Simulated wheel trajectory when operating_mode is 'simulation'",
    )
    launch_dashboard_arg = DeclareLaunchArgument(
        "launch_dashboard",
        default_value="true",
        description="Launch the PySide6 TELEOPERATION UGV CONTROL SYSTEM dashboard",
    )

    operating_mode = LaunchConfiguration("operating_mode")
    drive_mode = LaunchConfiguration("drive_mode")
    sim_scenario = LaunchConfiguration("sim_scenario")
    launch_dashboard = LaunchConfiguration("launch_dashboard")

    g923_node = Node(
        package="icv_teleop",
        executable="g923_input_node",
        name="g923_input_node",
        output="screen",
        parameters=[
            {
                "operating_mode": operating_mode,
                "sim_scenario": sim_scenario,
            }
        ],
    )

    robot_status_node = Node(
        package="icv_teleop",
        executable="robot_status_node",
        name="robot_status_node",
        output="screen",
        parameters=[{"operating_mode": operating_mode}],
    )

    safety_monitor_node = Node(
        package="icv_teleop",
        executable="safety_monitor_node",
        name="safety_monitor_node",
        output="screen",
        parameters=[{"operating_mode": operating_mode}],
    )

    vehicle_controller_node = Node(
        package="icv_teleop",
        executable="vehicle_controller_node",
        name="vehicle_controller_node",
        output="screen",
        parameters=[
            {
                "operating_mode": operating_mode,
                "drive_mode": drive_mode,
            }
        ],
    )

    dashboard_node = Node(
        package="icv_teleop",
        executable="teleop_dashboard",
        name="teleop_dashboard",
        output="screen",
        condition=IfCondition(launch_dashboard),
        arguments=["--mode", "ros"],
    )

    return LaunchDescription(
        [
            operating_mode_arg,
            drive_mode_arg,
            sim_scenario_arg,
            launch_dashboard_arg,
            g923_node,
            robot_status_node,
            safety_monitor_node,
            vehicle_controller_node,
            dashboard_node,
        ]
    )

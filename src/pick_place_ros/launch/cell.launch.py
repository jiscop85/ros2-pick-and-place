"""Simulated cell with a camera, perception, task and, on request, RViz.

    ros2 launch pick_place_ros cell.launch.py rviz:=true faults:=0.05
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGUMENTS = {"strategy": ("recover", "script, restart or recover"), "seed": ("1", "parts and faults"),
             "faults": ("0.0", "probability of every kind of fault"), "speed": ("1.0", "simulated per real second"),
             "camera": ("true", "find the parts in camera images; false: ideal detections with faults"),
             "rviz": ("false", "show the cell")}


def generate_launch_description():
    share = Path(get_package_share_directory("pick_place_ros"))
    faults, speed = (ParameterValue(LaunchConfiguration(k), value_type=float) for k in ("faults", "speed"))
    seed = ParameterValue(LaunchConfiguration("seed"), value_type=int)
    camera = ParameterValue(LaunchConfiguration("camera"), value_type=bool)
    clock = {"use_sim_time": True}
    return LaunchDescription([
        *(DeclareLaunchArgument(k, default_value=v, description=d) for k, (v, d) in ARGUMENTS.items()),
        Node(package="pick_place_ros", executable="sim_node", output="screen",
             parameters=[{"seed": seed, "speed": speed, "camera": camera, "wrong_detection": faults,
                          "missed_detection": faults, "slip": faults, "aborted_motion": faults}]),
        Node(package="pick_place_ros", executable="perception_node", output="screen", parameters=[clock],
             condition=IfCondition(LaunchConfiguration("camera"))),
        Node(package="pick_place_ros", executable="task_node", output="screen",
             parameters=[clock, {"seed": seed, "strategy": LaunchConfiguration("strategy")}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[clock, {"robot_description": (share / "urdf" / "arm.urdf").read_text()}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", str(share / "rviz" / "cell.rviz")],
             parameters=[clock], condition=IfCondition(LaunchConfiguration("rviz"))),
    ])

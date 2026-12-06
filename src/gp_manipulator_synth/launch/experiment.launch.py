import os
import json
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    scenario = arg("scenario")
    out_dir = os.path.expanduser(arg("out"))
    
    result_file = os.path.join(out_dir, scenario, "best_robot.json")
    urdf_file = os.path.join(out_dir, scenario, "best_robot.urdf")
    
    if not os.path.exists(result_file):
        raise FileNotFoundError(
            f"\n[ERROR] Best robot file not found at '{result_file}'.\n"
            f"Please run experiments first:\n"
            f"  ros2 run gp_manipulator_synth experiments --scenario {scenario}\n"
        )
        
    with open(urdf_file, "r") as f:
        urdf_content = f.read()

    print(f"\n[INFO] Loading best robot model from: {result_file}\n")

    rviz_cfg = os.path.join(get_package_share_directory("gp_manipulator_synth"), "rviz", "gp_config.rviz")
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf_content}], output="screen"),
        Node(package="gp_manipulator_synth", executable="viewer", output="screen",
             parameters=[{"result_file": result_file}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg], output="screen"),
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="points", description="Scenario name: points, pole, window"),
        DeclareLaunchArgument("out", default_value="~/gp_results", description="Base output directory"),
        OpaqueFunction(function=setup),
    ])

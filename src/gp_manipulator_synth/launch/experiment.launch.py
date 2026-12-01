import json
import os
import time
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def setup(context):
    from gp_manipulator_synth.config import CFG
    from gp_manipulator_synth.scenes import get_scene
    from gp_manipulator_synth.fitness import evaluate
    from gp_manipulator_synth.genetic import run_gp, describe
    from gp_manipulator_synth.urdf_builder import build_urdf
    from gp_manipulator_synth.plots import plot_fitness

    arg = lambda n: LaunchConfiguration(n).perform(context)
    scenario = arg("scenario")
    cfg = dict(CFG, generations=int(arg("generations")), pop_size=int(arg("pop_size")),
               mutation_rate=float(arg("mutation_rate")), seed=int(arg("seed")))

    scene = get_scene(scenario)
    best, history = run_gp(lambda g: evaluate(g, scene, cfg), cfg, log=print)

    print("\nNajlepší:", describe(best))

    out = os.path.join(os.path.expanduser(arg("out")), scenario)
    os.makedirs(out, exist_ok=True)
    urdf = build_urdf(best["genes"])
    result_file = os.path.join(out, "best_robot.json")
    json.dump({"scenario": scenario, "genes": best["genes"], "angles": best["angles"],
               "fitness": best["fitness"]}, open(result_file, "w"), indent=2)
    open(os.path.join(out, "best_robot.urdf"), "w").write(urdf)
    
    # Генерация уникального имени для графика с текущим временем
    time_str = time.strftime("%H-%M-%S")
    file_name = f"fitness_{time_str}.png"
    
    plot_fitness({f"{scenario}, mutation={cfg['mutation_rate']}": [history]},
                 os.path.join(out, file_name), f"Scenario: {scenario}")
    
    print("Graf a súbory:", out)

    rviz_cfg = os.path.join(get_package_share_directory("gp_manipulator_synth"), "rviz", "gp_config.rviz")
    return [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}], output="screen"),
        Node(package="gp_manipulator_synth", executable="viewer", output="screen",
             parameters=[{"result_file": result_file}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg], output="screen"),
    ]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="points"),
        DeclareLaunchArgument("generations", default_value="40"),
        DeclareLaunchArgument("pop_size", default_value="35"),
        DeclareLaunchArgument("mutation_rate", default_value="0.4"),
        DeclareLaunchArgument("seed", default_value="0"),
        DeclareLaunchArgument("out", default_value="~/gp_results"),
        OpaqueFunction(function=setup),
    ])
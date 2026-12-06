import argparse
import json
import os
import sys
import rclpy
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node as LaunchNode
from launch.launch_service import LaunchService

from gp_manipulator_synth.config import CFG
from gp_manipulator_synth.scenes import SCENES, get_scene
from gp_manipulator_synth.fitness import evaluate_manipulator
from gp_manipulator_synth.genetic import execute_gp, describe_individual
from gp_manipulator_synth.plots import plot_seeds_comparison
from gp_manipulator_synth.urdf_builder import build_urdf

def main():
    parser = argparse.ArgumentParser(description="Run GP experiments across multiple seeds and launch visualization")
    parser.add_argument("--scenario", default="points", choices=list(SCENES))
    parser.add_argument("--runs", type=int, default=5, help="Number of runs (seeds from 0 to runs-1)")
    parser.add_argument("--seeds", type=int, nargs="+", help="Specific list of seeds to run (overrides runs)")
    parser.add_argument("--generations", type=int, default=CFG["generations"], help="Number of generations per run")
    parser.add_argument("--out", default=os.path.expanduser("~/gp_results"))
    parser.add_argument("--no_vis", action="store_true", help="Do not automatically launch RViz2/viewer after experiments")
    args = parser.parse_args()

    scene = get_scene(args.scenario)
    seeds_list = args.seeds if args.seeds else list(range(args.runs))
    
    out_dir = os.path.join(args.out, args.scenario)
    os.makedirs(out_dir, exist_ok=True)
    
    runs_summary = []
    best_overall_ind = None
    best_overall_seed = None

    print(f"\n" + "="*65)
    print(f" EXPERIMENT SERIES START: Scenario '{args.scenario}' ({len(seeds_list)} seeds, {args.generations} generations)")
    print("="*65)

    for seed_val in seeds_list:
        cfg = dict(CFG, generations=args.generations, seed=seed_val)
        
        def eval_func(g):
            return evaluate_manipulator(g, scene, cfg)
            
        run_tag = f"{args.scenario} (seed={seed_val})"
        best_ind, history = execute_gp(eval_func, cfg, log_fn=lambda s: print(f"[{run_tag}] {s}"))
        
        runs_summary.append({
            "seed": seed_val,
            "fitness": best_ind["fitness"],
            "error_mm": best_ind["error"] * 1000,
            "collisions": best_ind["collisions"],
            "genes": best_ind["genes"],
            "angles": best_ind["angles"],
            "history": history
        })
        
        print(f"--> Finished {run_tag}: {describe_individual(best_ind)}\n")

        if best_overall_ind is None or best_ind["fitness"] < best_overall_ind["fitness"]:
            best_overall_ind = best_ind
            best_overall_seed = seed_val

    # 1. Generate single comparative plot for all seeds
    comp_plot_path = os.path.join(out_dir, "seeds_comparison.png")
    plot_seeds_comparison(runs_summary, comp_plot_path, title=f"Scenario: {args.scenario} | Comparative Seeds Analysis")
    print(f"[INFO] Comparative seeds plot saved to: {comp_plot_path}")

    # Save summary JSON for all runs
    summary_json_path = os.path.join(out_dir, "runs_summary.json")
    with open(summary_json_path, "w") as f:
        json.dump(runs_summary, f, indent=2)

    # Save absolute best robot artifacts (URDF + JSON)
    best_urdf = build_urdf(best_overall_ind["genes"])
    best_json_path = os.path.join(out_dir, "best_robot.json")
    best_urdf_path = os.path.join(out_dir, "best_robot.urdf")
    
    with open(best_json_path, "w") as f:
        json.dump({
            "scenario": args.scenario,
            "seed": best_overall_seed,
            "genes": best_overall_ind["genes"],
            "angles": best_overall_ind["angles"],
            "fitness": best_overall_ind["fitness"],
            "error_mm": best_overall_ind["error"] * 1000,
            "collisions": best_overall_ind["collisions"]
        }, f, indent=2)
        
    with open(best_urdf_path, "w") as f:
        f.write(best_urdf)

    # 2. Print minimalist comparison table and best robot stats
    print("\n" + "="*65)
    print(f" EXPERIMENT COMPARISON TABLE (Scenario: {args.scenario})")
    print("="*65)
    print(f" {'Seed':<6} | {'Best Fitness':<12} | {'Target Error':<12} | {'Joints':<6} | {'Collisions':<10}")
    print("-" * 65)
    for r in runs_summary:
        print(f" {r['seed']:<6} | {r['fitness']:12.2f} | {r['error_mm']:9.2f} mm | {len(r['genes']):<6} | {r['collisions']:<10}")
    print("="*65)
    print(f" ABSOLUTE BEST ROBOT SELECTED (Seed {best_overall_seed}):")
    print(f"   - Fitness Cost : {best_overall_ind['fitness']:.2f}")
    print(f"   - Target Error : {best_overall_ind['error'] * 1000:.2f} mm")
    print(f"   - Collisions   : {best_overall_ind['collisions']}")
    print(f"   - Links Count  : {len(best_overall_ind['genes'])}")
    print(f"   - Genotype     : " + " -> ".join(f"[{a}:{l:.2f}m]" for a, l in best_overall_ind["genes"]))
    print(f"   - Saved URDF   : {best_urdf_path}")
    print(f"   - Saved JSON   : {best_json_path}")
    print("="*65 + "\n")

    # 3. Automatically launch ROS 2 / RViz2 visualization
    if not args.no_vis:
        print("[INFO] Launching ROS 2 visualization (robot_state_publisher, viewer, rviz2)...")
        print("[INFO] Press Ctrl+C to exit visualization and terminate nodes.")
        
        rclpy.init()
        try:
            pkg_share = get_package_share_directory("gp_manipulator_synth")
            rviz_cfg = os.path.join(pkg_share, "rviz", "gp_config.rviz")
            
            ld = LaunchDescription([
                LaunchNode(package="robot_state_publisher", executable="robot_state_publisher",
                           parameters=[{"robot_description": best_urdf}], output="screen"),
                LaunchNode(package="gp_manipulator_synth", executable="viewer", output="screen",
                           parameters=[{"result_file": best_json_path}]),
                LaunchNode(package="rviz2", executable="rviz2", arguments=["-d", rviz_cfg], output="screen"),
            ])
            
            ls = LaunchService()
            ls.include_launch_description(ld)
            sys.exit(ls.run())
        except KeyboardInterrupt:
            print("\n[INFO] Visualization terminated by user.")
            rclpy.shutdown()

if __name__ == "__main__":
    main()

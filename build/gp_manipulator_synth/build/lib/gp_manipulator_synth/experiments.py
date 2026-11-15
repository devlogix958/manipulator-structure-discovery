"""Headless experiment runner for generating reports and plots.
Example: ros2 run gp_manipulator_synth experiments --scenario window --param mutation_rate --values 0.1 0.4 0.7 --runs 3
"""

import argparse
import json
import os
from gp_manipulator_synth.config import CFG
from gp_manipulator_synth.scenes import SCENES, get_scene
from gp_manipulator_synth.fitness import evaluate_manipulator
from gp_manipulator_synth.genetic import execute_gp, describe_individual
from gp_manipulator_synth.plots import plot_fitness

def run_experiments():
    parser = argparse.ArgumentParser(description="Run headless GP experiments")
    parser.add_argument("--scenario", default="points", choices=list(SCENES))
    parser.add_argument("--param", choices=list(CFG), help="Config parameter to vary")
    parser.add_argument("--values", type=float, nargs="+", help="Values for the varied parameter")
    parser.add_argument("--runs", type=int, default=3, help="Number of runs per configuration")
    parser.add_argument("--generations", type=int, default=CFG["generations"])
    parser.add_argument("--out", default=os.path.expanduser("~/gp_results"))
    args = parser.parse_args()

    scene = get_scene(args.scenario)
    groups = {}
    run_logs = []
    
    # Run loop over varied parameter values (or just one baseline run)
    param_values = args.values if args.param else [None]
    
    for value in param_values:
        label = f"{args.param}={value:g}" if args.param else "baseline"
        groups[label] = []
        
        for run_idx in range(args.runs):
            cfg = dict(CFG, generations=args.generations, seed=run_idx)
            if args.param:
                cfg[args.param] = type(CFG[args.param])(value)
                
            def eval_func(g):
                return evaluate_manipulator(g, scene, cfg)
                
            best_ind, history = execute_gp(eval_func, cfg, log_fn=lambda s: print(f"[{label} #{run_idx}] {s}"))
            
            groups[label].append(history)
            run_logs.append({
                "label": label,
                "seed": run_idx,
                "fitness": best_ind["fitness"],
                "genes": best_ind["genes"],
                "history": history
            })
            print(f"== {label} #{run_idx}: {describe_individual(best_ind)}")

    # Save results and generate plots
    out_dir = os.path.join(args.out, args.scenario)
    os.makedirs(out_dir, exist_ok=True)
    
    file_prefix = args.param or "baseline"
    
    plot_path = os.path.join(out_dir, f"series_{file_prefix}.png")
    plot_fitness(groups, plot_path, f"Scenario: {args.scenario}")
    
    json_path = os.path.join(out_dir, f"series_{file_prefix}.json")
    with open(json_path, "w") as f:
        json.dump(run_logs, f, indent=2)
        
    print(f"Results saved to {out_dir}")

if __name__ == "__main__":
    run_experiments()
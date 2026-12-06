import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["axes.unicode_minus"] = False
plt.rcParams["font.family"] = "DejaVu Sans"

def plot_seeds_comparison(runs_summary, path, title):
    """
    Plots a single comparative figure for all seeds in the experiment series.
    Left panel: Best Fitness Cost per generation for all seeds.
    Right panel: Best Target Error (mm) per generation for all seeds.
    """
    fig, (ax_fit, ax_err) = plt.subplots(1, 2, figsize=(14, 5.5))
    
    for r in runs_summary:
        seed_val = r["seed"]
        history = r["history"]
        x_axis = np.arange(1, len(history["best_fitness"]) + 1)
        
        label_str = f"Seed {seed_val}"
        ax_fit.plot(x_axis, history["best_fitness"], lw=1.8, label=label_str)
        ax_err.plot(x_axis, history["best_error_mm"], lw=1.8, label=label_str)
        
    ax_fit.set(title="Best Fitness Cost (lower = better)", xlabel="Generation", ylabel="Fitness Cost", yscale="log")
    ax_fit.grid(alpha=0.3, which="both")
    ax_fit.legend(loc="upper right", fontsize=9)

    ax_err.set(title="Mean Target Error", xlabel="Generation", ylabel="Error (mm)", yscale="log")
    ax_err.grid(alpha=0.3, which="both")
    ax_err.legend(loc="upper right", fontsize=9)

    fig.suptitle(title, fontsize=13, fontweight="bold")
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)

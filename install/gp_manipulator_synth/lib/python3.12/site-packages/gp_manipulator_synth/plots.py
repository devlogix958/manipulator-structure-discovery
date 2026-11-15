"""Plots fitness history for reporting."""

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

def plot_fitness(groups, path, title):
    """Plots fitness and error histories. groups = {label: [history1, ...]}. Lines = mean, shaded = min/max."""
    fig, (ax_fit, ax_err) = plt.subplots(1, 2, figsize=(12, 4.5))
    
    for label, histories in groups.items():
        for key, ax in (("best_fitness", ax_fit), ("best_error_mm", ax_err)):
            curves = np.array([h[key] for h in histories])
            x_axis = np.arange(1, curves.shape[1] + 1)
            
            mean_curve = curves.mean(axis=0)
            min_curve = curves.min(axis=0)
            max_curve = curves.max(axis=0)
            
            line, = ax.plot(x_axis, mean_curve, lw=2, label=f"{label} ({len(histories)} runs)")
            if len(histories) > 1:
                ax.fill_between(x_axis, min_curve, max_curve, alpha=0.2, color=line.get_color())
                
    ax_fit.set(title="Best Fitness (lower = better)", xlabel="Generation", ylabel="Fitness", yscale="log")
    ax_err.set(title="Mean Target Error", xlabel="Generation", ylabel="Error (mm)", yscale="log")
    
    for ax in (ax_fit, ax_err):
        ax.grid(alpha=0.3, which="both")
        ax.legend()
        
    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
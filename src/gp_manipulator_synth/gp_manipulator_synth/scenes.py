"""Three experimental scenes: targets and box obstacles (x_min, x_max, y_min, y_max, z_min, z_max)."""

import numpy as np

SCENES = {
    # 1: Only targets, no obstacles
    "points": {
        "targets": [
            (0.45, 0.30, 0.20), (-0.35, 0.50, 0.50), (-0.40, -0.35, 0.80),
            (0.30, -0.45, 0.40), (0.15, 0.15, 1.05)
        ],
        "obstacles": [],
    },
    # 2: Low obstacle, must navigate over it
    "pole": {
        "targets": [
            (0.50, 0.20, 0.70), (-0.30, 0.40, 0.60), (-0.35, -0.30, 0.80),
            (0.45, -0.30, 0.65), (0.10, 0.10, 1.00)
        ],
        "obstacles": [
            (0.15, 0.35, -0.50, 0.50, 0.0, 0.50)
        ],
    },
    # 3: Wall with a window (window: y -0.15..0.15, z 0.35..0.65).
    # Route goes behind the wall, through the window, in front of the wall, etc.
    "window": {
        "targets": [
            (-0.30, 0.30, 0.50), (0.22, 0.00, 0.50), (0.45, 0.10, 0.50),
            (0.40, -0.10, 0.55), (0.22, 0.00, 0.50), (-0.30, -0.30, 0.70)
        ],
        "obstacles": [
            (0.20, 0.25, -0.60, 0.60, 0.00, 0.35),    # Below window
            (0.20, 0.25, -0.60, 0.60, 0.65, 0.90),    # Above window
            (0.20, 0.25, -0.60, -0.15, 0.35, 0.65),   # Left of window
            (0.20, 0.25, 0.15, 0.60, 0.35, 0.65),     # Right of window
        ],
    },
}

def get_scene(name):
    """Retrieves a scene by name."""
    return SCENES[name]

def segment_hits_box(p1, p2, box, margin=0.0):
    """Checks if line segment p1-p2 intersects the box (expanded by margin)."""
    num_samples = max(3, int(np.linalg.norm(p2 - p1) / 0.01))
    t_values = np.linspace(0.0, 1.0, num_samples)[:, None]
    points = p1 + t_values * (p2 - p1)
    
    lower_bounds = np.array([box[0], box[2], box[4]]) - margin
    upper_bounds = np.array([box[1], box[3], box[5]]) + margin
    
    return bool(np.any(np.all((points >= lower_bounds) & (points <= upper_bounds), axis=1)))

def box_center_size(box):
    """Returns center and size of a box defined by min/max limits."""
    center = ((box[0] + box[1]) / 2, (box[2] + box[3]) / 2, (box[4] + box[5]) / 2)
    size = (box[1] - box[0], box[3] - box[2], box[5] - box[4])
    return center, size
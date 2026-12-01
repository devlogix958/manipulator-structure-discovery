import numpy as np


SCENES = {

    "points": {
        "targets": [
            (0.45, 0.30, 0.20),
            (-0.35, 0.50, 0.50),
            (-0.40, -0.35, 0.80),
            (0.30, -0.45, 0.40),
            (0.15, 0.15, 1.05)
        ],
        "obstacles": [],
    },

    "pole": {
        "targets": [
            (0.50, 0.20, 0.20),
            (-0.30, 0.40, 0.60),
            (-0.35, -0.30, 0.80),
            (0.45, -0.30, 0.15),
            (0.10, 0.10, 1.00)
        ],
        "obstacles": [
            (0.15, 0.35, -0.50, 0.50, 0.0, 0.50)
        ],
    },

  "window": {
    "targets": [
        (-0.20,  0.20, 0.50),
        (0.15,   0.00, 0.50),
        (0.37,   0.00, 0.50),   
        (0.58,   0.08, 0.50),  
        (0.55,  -0.08, 0.56),
        (0.37,   0.00, 0.50),
        (0.15,   0.00, 0.50),
        (-0.20, -0.20, 0.60),
    ],
        "obstacles": [
            
            (0.35, 0.40, -0.60, 0.60, 0.00, 0.35),
            (0.35, 0.40, -0.60, 0.60, 0.65, 0.90),
            (0.35, 0.40, -0.60, -0.15, 0.35, 0.65),
            (0.35, 0.40, 0.15, 0.60, 0.35, 0.65),
        ],
    },
}


def get_scene(name):
    return SCENES[name]


def segment_hits_box(p1, p2, box, margin=0.0):

    p1 = np.asarray(p1, dtype=float)
    p2 = np.asarray(p2, dtype=float)

    num_samples = int(np.linalg.norm(p2 - p1) / 0.01)

    if num_samples < 3:
        num_samples = 3

    t_values = np.linspace(
        0.0,
        1.0,
        num_samples
    )[:, None]

    points = p1 + t_values * (p2 - p1)

    lower_bounds = np.array([
        box[0],
        box[2],
        box[4]
    ]) - margin

    upper_bounds = np.array([
        box[1],
        box[3],
        box[5]
    ]) + margin

    return bool(
        np.any(
            np.all(
                (points >= lower_bounds) & (points <= upper_bounds),
                axis=1
            )
        )
    )


def box_center_size(box):

    center = (
        (box[0] + box[1]) / 2,
        (box[2] + box[3]) / 2,
        (box[4] + box[5]) / 2
    )

    size = (
        box[1] - box[0],
        box[3] - box[2],
        box[5] - box[4]
    )

    return center, size
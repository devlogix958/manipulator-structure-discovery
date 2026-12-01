import numpy as np
if not hasattr(np, "Inf"):
    np.Inf = np.inf
from scipy.optimize import least_squares

BASE_HEIGHT = 0.10
JOINT_LIMIT = (-3.14159, 3.14159)

def get_rotation_matrix(axis, angle):
    c, s = np.cos(angle), np.sin(angle)
    if axis == "X":
        return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]])
    if axis == "Y":
        return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]])
    # Default to Z
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])

def get_translation_z_matrix(length):
    T = np.eye(4)
    T[2, 3] = length
    return T

def calculate_joint_positions(genes, angles):
    transform = get_translation_z_matrix(BASE_HEIGHT)

    x = transform[0, 3]
    y = transform[1, 3]
    z = transform[2, 3]

    positions = [[x, y, z]]
    
    for (axis, length), q in zip(genes, angles):
        rotation_matrix = get_rotation_matrix(axis, q)

        translation_matrix = get_translation_z_matrix(length)

        transform = transform @ rotation_matrix

        transform = transform @ translation_matrix  

        x = transform[0, 3]
        y = transform[1, 3]
        z = transform[2, 3]

        positions.append([x, y, z])
        
    return positions

def get_tip_position(genes, angles):
    return calculate_joint_positions(genes, angles)[-1]

def solve_inverse_kinematics(genes, target, initial_guess):
    limit_low, limit_high = JOINT_LIMIT
    target_array = np.asarray(target, float)
    
    def residual_error(q):
        pos_error = get_tip_position(genes, q) - target_array
        reg_error = 0.005 * q
        return np.concatenate([pos_error, reg_error])
        
    try:
        bounded_guess = np.clip(initial_guess, limit_low, limit_high)
        result = least_squares(
            residual_error, bounded_guess, bounds=(limit_low, limit_high),
            ftol=1e-4, xtol=1e-4, max_nfev=45
        )
        optimal_angles = result.x
    except Exception:
        optimal_angles = np.asarray(initial_guess, float)
        
    final_error = float(np.linalg.norm(get_tip_position(genes, optimal_angles) - target_array))
    return optimal_angles, final_error


def segment_distance(p1, q1, p2, q2):

    d1 = q1 - p1
    d2 = q2 - p2

    r = p1 - p2

    a = d1 @ d1
    e = d2 @ d2
    f = d2 @ r

    def clip(x):
        if x < 0.0:
            return 0.0
        elif x > 1.0:
            return 1.0
        else:
            return x

    if a <= 1e-12 and e <= 1e-12:
        return float(np.linalg.norm(r))

    if a <= 1e-12:
        s = 0.0
        t = clip(f / e)

    else:
        c = d1 @ r

        if e <= 1e-12:
            s = clip(-c / a)
            t = 0.0

        else:
            b = d1 @ d2
            denom = a * e - b * b

            if denom > 1e-12:
                s = clip((b * f - c * e) / denom)
            else:
                s = 0.0

            t = (b * s + f) / e

            if t < 0.0:
                t = 0.0
                s = clip(-c / a)

            elif t > 1.0:
                t = 1.0
                s = clip((b - c) / a)

    point1 = p1 + d1 * s
    point2 = p2 + d2 * t

    distance = np.linalg.norm(point1 - point2)

    return float(distance)


# Aliases for backward compatibility
calculate_segment_distance = segment_distance
joint_positions = calculate_joint_positions
solve_ik = solve_inverse_kinematics
tip_position = get_tip_position
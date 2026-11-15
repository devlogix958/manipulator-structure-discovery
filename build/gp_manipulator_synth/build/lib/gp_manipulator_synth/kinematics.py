"""Kinematics module. Gene = (axis 'X'|'Y'|'Z', link_length)."""

import numpy as np
if not hasattr(np, "Inf"):
    np.Inf = np.inf
from scipy.optimize import least_squares

BASE_HEIGHT = 0.10
JOINT_LIMIT = (-3.14159, 3.14159)

def get_rotation_matrix(axis, angle):
    """Returns a 4x4 rotation matrix for the given axis and angle."""
    c, s = np.cos(angle), np.sin(angle)
    if axis == "X":
        return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]])
    if axis == "Y":
        return np.array([[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]])
    # Default to Z
    return np.array([[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])

def get_translation_z_matrix(length):
    """Returns a 4x4 translation matrix along Z axis."""
    T = np.eye(4)
    T[2, 3] = length
    return T

def calculate_joint_positions(genes, angles):
    """Calculates 3D coordinates of all joints. T = Tz(base) * Rot(axis1,q1) * Tz(len1) ..."""
    transform = get_translation_z_matrix(BASE_HEIGHT)
    positions = [transform[:3, 3]]
    
    for (axis, length), q in zip(genes, angles):
        transform = transform @ get_rotation_matrix(axis, q) @ get_translation_z_matrix(length)
        positions.append(transform[:3, 3])
        
    return positions

def get_tip_position(genes, angles):
    """Returns the 3D position of the end-effector."""
    return calculate_joint_positions(genes, angles)[-1]

def solve_inverse_kinematics(genes, target, initial_guess):
    """Numerical Inverse Kinematics. Returns (joint_angles, error_distance)."""
    limit_low, limit_high = JOINT_LIMIT
    target_array = np.asarray(target, float)
    
    def residual_error(q):
        # Position error + small regularization to keep angles small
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
        # Fallback to initial guess on solver failure
        optimal_angles = np.asarray(initial_guess, float)
        
    final_error = float(np.linalg.norm(get_tip_position(genes, optimal_angles) - target_array))
    return optimal_angles, final_error

def segment_distance(p1, q1, p2, q2):
    
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    
    def clip(x): return min(1.0, max(0.0, x))
    
    if a <= 1e-12 and e <= 1e-12:
        return float(np.linalg.norm(r))
    if a <= 1e-12:
        s, t = 0.0, clip(f / e)
    else:
        c = d1 @ r
        if e <= 1e-12:
            s, t = clip(-c / a), 0.0
        else:
            b = d1 @ d2
            denom = a * e - b * b
            s = clip((b * f - c * e) / denom) if denom > 1e-12 else 0.0
            t = (b * s + f) / e
            if t < 0.0:
                t, s = 0.0, clip(-c / a)
            elif t > 1.0:
                t, s = 1.0, clip((b - c) / a)
    return float(np.linalg.norm((p1 + d1 * s) - (p2 + d2 * t)))

# Aliases for backward compatibility
calculate_segment_distance = segment_distance
joint_positions = calculate_joint_positions
solve_ik = solve_inverse_kinematics
tip_position = get_tip_position
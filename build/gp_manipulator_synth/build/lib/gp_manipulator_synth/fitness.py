"""Оценка робота: точность + штрафы + столкновения (с препятствиями и сам с собой) + резкость."""
import numpy as np
from gp_manipulator_synth.kinematics import joint_positions, solve_ik, segment_distance
from gp_manipulator_synth.scenes import segment_hits_box

LINK_MARGIN = 0.045       # запас до препятствия
SELF_DIST = 0.07          # минимум между осями несмежных звеньев (радиус звена + радиус сустава)


def self_collides(points):
    """Звенья i и j (j >= i+2, не соседние) не должны подходить ближе SELF_DIST."""
    n = len(points) - 1
    for i in range(n):
        for j in range(i + 2, n):
            if segment_distance(points[i], points[i + 1], points[j], points[j + 1]) < SELF_DIST:
                return True
    return False


def motion_collides(genes, q_from, q_to, obstacles):
    """Возвращает (столкновение с препятствием, самостолкновение) по позам всего перехода."""
    hit_obstacle = hit_self = False
    steps = max(10, int(np.ceil(np.max(np.abs(q_to - q_from)) / 0.05)))
    for t in np.linspace(0.0, 1.0, steps + 1):
        pts = joint_positions(genes, (1 - t) * q_from + t * q_to)
        if not hit_self and self_collides(pts):
            hit_self = True
        if not hit_obstacle and obstacles:
            for p1, p2 in zip(pts[:-1], pts[1:]):
                if any(segment_hits_box(p1, p2, box, LINK_MARGIN) for box in obstacles):
                    hit_obstacle = True
                    break
        if hit_self and (hit_obstacle or not obstacles):
            break
    return hit_obstacle, hit_self


def evaluate(genes, scene, cfg):
    targets, obstacles, n = scene["targets"], scene["obstacles"], len(genes)

    angles, total_error, guess = [], 0.0, np.zeros(n)
    for target in targets:
        q, err = solve_ik(genes, target, guess)
        if err > 0.05:                                   # вторая попытка со случайного старта
            q2, err2 = solve_ik(genes, target, np.random.uniform(-1.5, 1.5, n))
            if err2 < err:
                q, err = q2, err2
        angles.append(q)
        total_error += err
        guess = q

    excess = max(0.0, sum(l for _, l in genes) - cfg["max_total_length"])
    cost_distance = cfg["w_distance"] * total_error
    cost_length = cfg["w_length"] * (excess ** 2 + excess)
    cost_links = cfg["w_links"] * n

    obstacle_hits, self_hits, motion = 0, 0, 0.0
    for i in range(len(angles)):                          # замкнутый маршрут
        q_from, q_to = angles[i], angles[(i + 1) % len(angles)]
        motion += float(np.sum(np.abs(q_to - q_from)))
        hit_o, hit_s = motion_collides(genes, q_from, q_to, obstacles)
        obstacle_hits += hit_o
        self_hits += hit_s

    collisions = obstacle_hits + self_hits
    return {"fitness": float(cost_distance + cost_length + cost_links
                             + cfg["w_collision"] * collisions + cfg["w_motion"] * motion),
            "error": float(total_error / len(targets)),
            "collisions": collisions,
            "self_collisions": self_hits,
            "motion": motion,
            "angles": [q.tolist() for q in angles]}

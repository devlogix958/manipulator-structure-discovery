import numpy as np
from gp_manipulator_synth.kinematics import calculate_joint_positions, solve_inverse_kinematics
from gp_manipulator_synth.scenes import segment_hits_box

LINK_MARGIN = 0.045  # Safety margin for link/joint radius

def check_motion_collision(genes, q_start, q_end, obstacles):

    max_rotation = np.max(np.abs(q_end - q_start))

    calculated_steps = int(np.ceil(max_rotation/0.05))

    if calculated_steps > 10:
        num_steps = calculated_steps
    else:
        num_steps = 10

    t_values = np.linspace(0.0, 1.0, num_steps + 1) 

    for t in t_values:
        interpolated_q = (1 - t) * q_start + t * q_end 
        points = calculate_joint_positions(genes, interpolated_q)

        num_points = len(points)
        for i in range(num_points - 1):
            p1 = points[i]
            p2 = points[i + 1]

            for box in obstacles:
                is_hit = segment_hits_box(p1, p2, box, LINK_MARGIN)
                if is_hit == True:
                    return True
    return False

def evaluate_manipulator(genes, scene, cfg):

    targets = scene["targets"]
    obstacles = scene["obstacles"]
    num_links = len(genes)
    
    angles_list = []
    total_ik_error = 0.0
    initial_guess = np.zeros(num_links)

    for target in targets:
        q_sol, err = solve_inverse_kinematics(genes, target, initial_guess)
        
        if err > 0.05:
            random_guess = np.random.uniform(-1.5, 1.5, num_links)
            q_sol_alt, err_alt = solve_inverse_kinematics(genes, target, random_guess)
            if err_alt < err:
                q_sol = q_sol_alt
                err = err_alt
                
        angles_list.append(q_sol)
        total_ik_error = total_ik_error + err
        initial_guess = q_sol

    total_length = 0.0
    for gene in genes:
        length = gene[1]
        total_length = total_length + length

    length_excess = total_length - cfg["max_total_length"]
    if length_excess < 0.0:
        length_excess = 0.0

    cost_distance = cfg["w_distance"] * total_ik_error
    cost_length = cfg["w_length"] * (length_excess ** 2 + length_excess)
    cost_links = cfg["w_links"] * num_links

    collision_count = 0
    total_motion = 0.0

    num_angles = len(angles_list)
    for i in range(num_angles):
        q_from = angles_list[i]

        next_index = i + 1
        if next_index == num_angles:
            next_index = 0
        q_to = angles_list[next_index]

        total_motion = total_motion + float(np.sum(np.abs(q_to - q_from)))

        if len(obstacles) > 0:
            is_collision = check_motion_collision(genes, q_from, q_to, obstacles)
            if is_collision == True:
                collision_count = collision_count + 1

        final_fitness = float(cost_distance + cost_length + cost_links + cfg["w_collision"] * collision_count + cfg["w_motion"] * total_motion)

        final_angles_list = []
    for q in angles_list:
        final_angles_list.append(q.tolist())
        
    result_dict = {
        "fitness": final_fitness,
        "error": float(total_ik_error / len(targets)),
        "collisions": collision_count,
        "motion": total_motion,
        "angles": final_angles_list
    }
    return result_dict
evaluate = evaluate_manipulator
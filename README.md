# GP Manipulator Synth (gp_manipulator_synth)

Evolutionary synthesis of serial robot manipulator morphology and kinematics in ROS 2 Jazzy.

This project addresses the automated structural design (topology and link parameters) of a robotic manipulator tailored to specific 3D workspaces with obstacles. Instead of manually selecting degrees of freedom (DOF), joint axes, and link lengths, the algorithm evolves an optimal kinematic chain capable of reaching all target points while avoiding collisions along the entire motion trajectory.

---

## Methodology and Algorithmic Core

The system uses a **Variable-Length Genetic Algorithm (VLGA)**, applying principles of **Genetic Programming (GP)** to morphological evolution:

* **Genome Representation:** Each individual is a variable-length list of genes (bounded between `min_links` and `max_links`). Every gene encodes a rotational joint axis (`X`, `Y`, or `Z`) and a link length $L \in [L_{\min}, L_{\max}]$.
* **Structural and Parametric Operators:** Evolution explores both topology and geometry through structural mutations (adding a new joint or deleting an existing joint), axis mutations, continuous Gaussian perturbations of link lengths, and one-point crossover.
* **Inverse Kinematics (IK):** Target joint configurations are computed numerically via non-linear least squares (`scipy.optimize.least_squares` using the Trust Region Reflective algorithm with joint limit bounds $[-\pi, \pi]$).
* **Continuous Trajectory Collision Checking:** Collision detection evaluates not only static poses at target points, but also the interpolated joint-space path ($q_{\text{start}} \to q_{\text{end}}$) against 3D Axis-Aligned Bounding Boxes (AABB).
* **Stagnation Recovery:** To escape local minima in constrained environments (such as narrow passages), the population undergoes a diversity shake (`population shake`) by injecting random immigrants whenever the best fitness stagnates for a specified number of generations.

### Objective Function

The fitness function minimizes a weighted sum of penalties (lower is better):

$$F = w_{\text{dist}} \cdot \bar{e}_{\text{pos}} + w_{\text{col}} \cdot N_{\text{collisions}} + w_{\text{len}} \cdot \max(0, L_{\text{total}} - L_{\max}) + w_{\text{links}} \cdot N_{\text{links}} + w_{\text{motion}} \cdot \Delta q$$

where:
* $\bar{e}_{\text{pos}}$ — mean Euclidean position error across all targets,
* $N_{\text{collisions}}$ — total number of colliding segments along the trajectory,
* $L_{\text{total}}$ — total arm length ($L_{\max}$ is the maximum allowed threshold),
* $N_{\text{links}}$ — total number of joints/links,
* $\Delta q$ — penalty regularizing excessive joint displacements between consecutive targets.

---

## Experimental Scenarios and Results

Below are the results for three benchmark workspaces of increasing complexity. Each section displays the synthesized manipulator executing the task in **RViz 2** alongside the evolutionary convergence plots (Best Fitness and Mean Target Error on a logarithmic scale).

### 1. Scenario: `points` (Unconstrained Workspace)

* **Objective:** Reach 5 spatially distributed target points in free 3D space while minimizing the number of links and total manipulator length.
* **Outcome:** The algorithm rapidly converges to a compact 4-DOF kinematic structure with a mean positioning error below **0.2 mm** and zero collisions.

<p align="center">
  <b>RViz 2 Simulation (GIF)</b><br><br>
  <img width="480" height="401" alt="Code_Generated_Image" src="https://github.com/user-attachments/assets/90f3492b-f328-4080-acac-f2429b0c74c3" />

</p>

<p align="center">
<b>Fitness and Error Convergence Plot</b><br><br>
<img width="1800" height="675" alt="fitness_14-23-44" src="https://github.com/user-attachments/assets/78f9c10d-d251-4544-92d3-4eb5a520b80f" />
</p>

---

### 2. Scenario: `pole` (Obstacle Avoidance)

* **Objective:** Sequentially reach targets located on opposite sides of a vertical barrier without colliding with the obstacle during point-to-point transitions.
* **Outcome:** As shown in the convergence plot, the evolutionary process escapes local minima at generations 82 and 142 by restructuring the joint axes to arch over the obstacle, reducing target error from over 100 mm down to **0.6 mm** with zero collisions.

<p align="center">
<b>RViz 2 Simulation (GIF)</b><br><br>
<img width="480" height="398" alt="Code_Generated_Image(2)" src="https://github.com/user-attachments/assets/c27be558-9999-4764-9c1f-a956f10d3f7b" />

</p>

<p align="center">
<b>Fitness and Error Convergence Plot</b><br><br>
<img width="1800" height="675" alt="fitness_14-01-48" src="https://github.com/user-attachments/assets/488e1cb5-956f-4aa4-a5a0-db5cac187931" />

</p>

---

### 3. Scenario: `window` (Narrow Passage Problem)

* **Objective:** Guide the end-effector from the front of a wall through a narrow window opening, reach multiple targets behind the wall, and safely retract the arm back through the opening.
* **Outcome:** The algorithm synthesizes a redundant manipulator capable of folding its intermediate joints in front of the wall and extending the end-effector linearly through the aperture. Final mean target error stabilizes at **~0.27 mm** with zero obstacle collisions.

<p align="center"> 
<b>RViz 2 Simulation (GIF)</b><br><br>
<img width="480" height="398" alt="Code_Generated_Image(1)" src="https://github.com/user-attachments/assets/2e788268-a91a-4bba-a7a1-c93a7966b5ea" />

</p>

<p align="center">
  <b>Fitness and Error Convergence Plot</b><br><br>
<img width="1800" height="675" alt="fitness_13-33-48" src="https://github.com/user-attachments/assets/66e1fc5d-ce78-40f6-a1a9-a6341cbd0a48" />

</p>

---

## Project Structure

~~~text
gp_manipulator_synth/
├── gp_manipulator_synth/
│   ├── config.py          # Hyperparameters, geometric bounds, and fitness weights
│   ├── scenes.py          # Workspace definitions (target coordinates, AABB obstacles, collision geometry)
│   ├── kinematics.py      # Forward (FK) and Inverse (IK) kinematics via rotation matrices
│   ├── fitness.py         # Multi-objective evaluation of morphology and joint-space trajectories
│   ├── genetic.py         # Evolutionary loop, tournament selection, crossover, mutation, stagnation shake
│   ├── urdf_builder.py    # Dynamic URDF generation with separate visual links and joint spheres
│   ├── plots.py           # Convergence visualization (Matplotlib)
│   ├── viewer.py          # ROS 2 node publishing /joint_states and /visualization_marker_array
│   └── experiments.py     # CLI runner for batch parameter sweeps
├── launch/
│   └── experiment.launch.py # Main launch pipeline: evolution -> URDF/JSON/PNG export -> RViz 2
└── rviz/
    └── gp_config.rviz     # Preconfigured RViz 2 layout
~~~

---

## Installation and Usage

### Prerequisites

* **OS:** Ubuntu 24.04 LTS
* **Middleware:** ROS 2 Jazzy Jalisco
* **Python Dependencies:** `numpy`, `scipy`, `matplotlib`

### Build Instructions

~~~bash
cd ~/ros2_ws
colcon build --packages-select gp_manipulator_synth --symlink-install
source install/setup.bash  # or source install/setup.zsh
~~~

### Running Experiments

~~~bash
# Scenario 1: Free-space target points
ros2 launch gp_manipulator_synth experiment.launch.py scenario:=points

# Scenario 2: Vertical obstacle avoidance
ros2 launch gp_manipulator_synth experiment.launch.py scenario:=pole

# Scenario 3: Narrow window passage
ros2 launch gp_manipulator_synth experiment.launch.py scenario:=window
~~~

### Launch Arguments

| Argument | Default | Description |
| :--- | :--- | :--- |
| `scenario` | `points` | Workspace scenario (`points`, `pole`, `window`) |
| `generations` | `150` | Number of evolutionary generations |
| `pop_size` | `150` | Population size per generation |
| `mutation_rate` | `0.4` | Probability of genome mutation |
| `seed` | `0` | Random seed for reproducibility |
| `out` | `~/gp_results` | Output directory for generated URDF, JSON, and plots |

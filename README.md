# GP Manipulator Synth (`gp_manipulator_synth`)

Evolutionary synthesis of serial robot manipulator morphology and kinematics in ROS 2 Jazzy.

This project automates structural design (joint count, rotational axes, and link lengths) for serial manipulators operating in 3D environments with obstacles. Instead of manually fixing degrees of freedom (DOF) and link dimensions, the algorithm evolves kinematic topologies that reach all target points while avoiding collisions along point-to-point trajectories.

---

## Methodology and Algorithmic Core

The framework uses a **Variable-Length Genetic Algorithm (VLGA)** applying **Genetic Programming (GP)** principles to robot morphology:

* **Genome Representation:** Each individual is a sequence of genes bounded by `min_links` and `max_links`. Each gene specifies a joint rotation axis (`X`, `Y`, or `Z`) and link length $L \in [L_{\min}, L_{\max}]$.
* **Evolutionary Operators:** Combines structural mutations (adding or removing joints), axis mutations, continuous link-length perturbations, and crossover to search both topology and geometry.
* **Inverse Kinematics (IK):** Target joint vectors are solved numerically using non-linear least squares (`scipy.optimize.least_squares` with Trust Region Reflective bounds).
* **Continuous Trajectory Collision Checking:** Evaluates both target poses and interpolated joint-space transitions ($q_{\text{start}} \to q_{\text{end}}$) against 3D Axis-Aligned Bounding Boxes (AABB).
* **Stagnation Recovery:** Applies diversity injections (`population shake`) when fitness stagnates across generations to escape local minima.

### Objective Function

The fitness function minimizes a weighted penalty cost (lower is better):

$$F = w_{\text{dist}} \cdot \bar{e}_{\text{pos}} + w_{\text{col}} \cdot N_{\text{collisions}} + w_{\text{len}} \cdot \max(0, L_{\text{total}} - L_{\max}) + w_{\text{links}} \cdot N_{\text{links}} + w_{\text{motion}} \cdot \Delta q$$

where $\bar{e}_{\text{pos}}$ is the mean target position error, $N_{\text{collisions}}$ is the number of colliding trajectory segments, $L_{\text{total}}$ is total manipulator length ($L_{\max}$ is the maximum allowed length), $N_{\text{links}}$ is the joint count, and $\Delta q$ penalizes large joint motion between targets.

---

## Multi-Seed Benchmark Summary

Summary of multi-seed evaluation (`Seeds 0..4`) across all three workspaces:

| Scenario | Best Seed | Best Fitness | Target Error | Joints | Collisions | Best Genotype |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `points` | Seed 4 | 5.24 | 0.18 mm | 4 | 0 | `[Y:0.18m] -> [Z:0.45m] -> [Y:0.48m] -> [Z:0.49m]` |
| `pole` | Seed 0 | 9.34 | 0.06 mm | 7 | 0 | `[X:0.48m] -> [Y:0.10m] -> [Z:0.21m] -> [Z:0.16m] -> [X:0.12m] -> [X:0.38m] -> [Z:0.14m]` |
| `window` | Seed 2 | 5.46 | 0.09 mm | 5 | 0 | `[X:0.60m] -> [Y:0.10m] -> [Y:0.10m] -> [X:0.48m] -> [Y:0.26m]` |

---

## Experimental Scenarios and Media

### 1. Scenario: `points` (Unconstrained Workspace)

Reaching target points in free space with minimal link count and zero collisions.

<p align="center">
  <b>RViz 2 Simulation </b><br><br>
  <img width="650" height="570" alt="screencast_2026-12-05" src="https://github.com/user-attachments/assets/a66d5d78-8a04-4413-8af8-9d62d6761d69" />

</p>

<p align="center">
  <b>Fitness and Error Convergence Plot</b><br><br>
  <img width="2100" height="825" alt="seeds_comparison" src="https://github.com/user-attachments/assets/29522c2e-86cb-44a1-b16b-a2d2688ca110" />
</p>

### 2. Scenario: `pole` (Vertical Obstacle Avoidance)

Reaching targets across a vertical barrier without collisions along the motion trajectory.

<p align="center">
  <b>RViz 2 Simulation </b><br><br>
  <img width="650" height="570" alt="screencast_2026-12-06" src="https://github.com/user-attachments/assets/0e5e95bb-9e47-4b53-aaef-ad0043847c36" />

</p>

<p align="center">
  <b>Fitness and Error Convergence Plot</b><br><br>
<img width="2100" height="825" alt="seeds_comparison" src="https://github.com/user-attachments/assets/4fb65687-1cf4-4168-8244-63e4b76fb2a6" />

</p>

### 3. Scenario: `window` (Narrow Passage Problem)

Passing through a window opening to reach targets and retracting safely with zero collisions.

<p align="center">
  <b>RViz 2 Simulation </b><br><br>
  [Screencast from 2026-12-06 12-06-28.webm](https://github.com/user-attachments/assets/ad472a95-f81e-4970-86e7-d52896255ff6)
</p>

<p align="center">
  <b>Fitness and Error Convergence Plot</b><br><br>
<img width="2100" height="825" alt="seeds_comparison" src="https://github.com/user-attachments/assets/915f41f7-3ca9-4e0a-b69c-0c7c806c90d9" />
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
| `generations` | `250` | Number of evolutionary generations |
| `pop_size` | `150` | Population size per generation |
| `mutation_rate` | `0.5` | Probability of genome mutation |
| `seed` | `0` | Random seed for reproducibility |
| `out` | `~/gp_results` | Output directory for generated URDF, JSON, and plots |

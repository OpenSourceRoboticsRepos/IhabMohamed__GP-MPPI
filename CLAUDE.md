# CLAUDE.md

## What this is

GP-MPPI (Mohamed, Ali, Liu, "GP-guided MPPI for Efficient Navigation in Complex Unknown Cluttered Environments",
IROS 2023). An MPPI local planner (2528 rollouts of 6 s at 30 Hz, CUDA kernel through PyCUDA) that gets subgoals from
a sparse GP fitted online to the lidar occupancy surface (GPflow, CPU). ROS 1 Noetic, Gazebo 11, Clearpath Jackal.
No global map, no training.

## Layout

- `gp_subgoal/` - `src/oc_srfc_proj.cpp` (lidar + odometry -> spherical occupancy surface, exact time sync),
  `scripts/gp_subgoals_sim.py` (sparse GP, variance threshold, frontiers, cost, topic `gp_subgoal`),
  `config/gp_subgoals_sim.yaml` (goal `gl_x gl_y gl_yaw`, weights).
- `mppi_control/` - `src/mppi_control_node.py` (30 Hz loop, recovery mode, writes `results/`),
  `scripts/mppi_control/mppi.py` (rollouts), `jackal.py` (kinematics and cost in CUDA),
  `resources/` (MPPI and costmap_2d parameters), `results/sim_results/` (one recorded run: MU1, recovery mode).
- `jackal_ros/` - Jackal description, control and Gazebo worlds (`maze1`, `forest0`, `forest1`).
- `velodyne_simulator/` - VLP-16 with 500 x 16 rays at 20 Hz, CPU ray sensor.

## Build / run (upstream)

```bash
catkin_make && source devel/setup.bash
roslaunch jackal_gazebo world_stage.launch env_name:=maze1
roslaunch gp_subgoal gp_subgoal_sim.launch                       # only for GP-MPPI
roslaunch mppi_control control_stage.launch gp_mppi:=true recovery_mode:=false
```
Start pose and goal of the other missions are commented lines in `world_stage.launch`, `sim_control_launcher.launch`
and `gp_subgoals_sim.yaml`; all three must agree.

## Docker (replication)

- `Dockerfile` - CUDA 11.3 + Ubuntu 20.04 + ROS Noetic, TensorFlow CPU 2.8.4, GPflow 2.5.2, PyCUDA 2022.2.2. An
  NVIDIA GPU is required for the MPPI kernel. `gp_subgoal` messages are generated before the rest of the build
  (`oc_srfc_proj` has no dependency on them in CMake, so a parallel build can fail).
- `docker/launch/` - headless versions of the upstream launch files with start pose and goal as arguments.
- `docker/gz_trial_logger/` - Gazebo system plugin: logs pose and contacts from the physics engine, and limits the
  real-time factor (`GZ_SPEED`).
- `docker/run_trials.py` (missions `forest mu1 mu2`, methods `mppi logmppi sm rm`), `docker/recorder.py` (topics,
  end of a trial), `docker/evaluate.py` (outcome, distance, speed, comparison with Table I),
  `docker/run_demo.sh` (default command: MU1 with MPPI and with GP-MPPI).

```bash
docker build -t osrr/ihabmohamed__gp-mppi:demo .
docker run --rm --gpus all --cpus=3 osrr/ihabmohamed__gp-mppi:demo
```

Replication result (5 trials per cell of Table I): GP-MPPI succeeded in 27 of 30 trials; in the maze MPPI and log-MPPI
were trapped in 20 of 20. Distances are close to the paper except MU1 in recovery mode, where 2 of 5 robots drove the
loop twice (45.5 m on average, paper 32.7 m).

Known issues: with GP-MPPI the controller crashes if no subgoal has arrived 2 s after its start (`desired_pose`); the
exact time synchroniser in `oc_srfc_proj` limits the subgoals to about 1 Hz in `maze1`. One demo trial of GP-MPPI can fail
by chance (3 of 30 scored trials did). The forest runs at 0.1 to 0.2 of real time on the CPU.

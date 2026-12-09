# CLAUDE.md

## What this is

SVPLAN, the code of "Swept Volume-Aware Trajectory Planning and MPC Tracking for Multi-Axle
Swerve-Drive AMRs" (Hu et al., ICRA 2025, DOI 10.1109/ICRA55743.2025.11127914, arXiv 2412.16875).
A 5-axle all-wheel-steering vehicle (8.07 x 2.73 m) in a Gazebo city world plans with
A* -> MINCO initial trajectory (L-BFGS) -> swept-volume-SDF trajectory optimisation (LMBM, the
implicit swept-volume SDF is evaluated by a CUDA kernel) and tracks the result with an OSQP MPC
that commands the 10 steering joints and 10 wheel velocities through ros2_control.

ROS 2 **Humble**, Gazebo 11 (classic), CUDA 12.x, Eigen 3.4, OSQP 1.0.0 + OsqpEigen 0.10.0,
LBFGSpp 0.4.0, PCL (README says 1.14 from source; apt 1.12 works).

## Layout (colcon packages)

- `route_planning/` -- one executable `route_planning` hosting 4 nodes in a MultiThreadedExecutor:
  - `A_Star_Node` (`src/A_Star_Node.cpp`): ApproximateTime sync of `/gazebo_laser_controller/out`
    (PointCloud2) and `/goal_pose` (PoseStamped, odom frame). Filters/clusters the cloud (PCL),
    rasterises lidar points + everything outside the hard-coded road rectangles
    (`include/A_Star_Node.hpp`, `roads`, `roads_side`) into a grid, runs A*, publishes
    `/A_Star_Planned_Path` (`astar_msgs/AStarPathArray`, includes obstacle points).
  - `Trajectory_Opimization_Node`: MINCO + LBFGSpp initial (x, y, yaw) trajectory ->
    `/Initial_Optimized_Trajectory`. Prints `Initial Optimized Successful: <cost>`.
  - `SDF_Opimization_Node` (`src/SDFOpimizationNode.cpp`, `src/SDF.cu`): LMBM (Fortran,
    `include/utils/lmbm_*.f`) optimisation with the swept-volume SDF on the GPU; prints
    `ret:`, `Successful Process took ... s.`, `swept area: ...`; publishes
    `/SDF_opimization_trajectory`.
  - `TFSubscriberNode`: TF lookups (`odom` <-> `car_base`, `car_base` <-> `laser_center`).
  - Config: `config/route_planning_config.yaml` (re-read on every callback, via an ABSOLUTE path
    hard-coded in 3 .cpp files).
- `control_mpc/` -- `control_mpc` executable: `ControlNode` (stores the SDF trajectory) and
  `MpcNode` (MPC.cpp, OSQP) publishing `/string_position_controller/commands` and
  `/wheel_velocity_controller/commands`. Config `config/size.yaml` (absolute path in 2 .cpp files).
- `multi_axle_vehicle_model/` (ament_python) -- xacro (car, VLP-like 32-beam `gpu_ray` lidar in
  `xacro/laser-32.xacro` with an absolute plugin path), `control/control.yaml`, `worlds/city.world`
  + `worlds/models` (copied to `~/.gazebo/models`), `launch/car.launch.py` (Gazebo + RViz).
- `gazebo_ros_velodyne_changed/` -- velodyne-style gpu_ray -> PointCloud2 plugin.
- `odom_pub/` (package `odom_plugin`) -- model plugin publishing `/odom` and TF odom->car_base
  (ground truth; odom == Gazebo world frame).
- `road_visualization/` -- RViz road markers. `msgs/` -- the three message packages.

## Build / run (native, upstream README)

Install deps, edit the 5 hard-coded `config_yaml_path` strings and the lidar plugin path, then
`colcon build`; run `ros2 launch multi_axle_vehicle_model car.launch.py`,
`ros2 run route_planning route_planning`, `ros2 run control_mpc control_mpc`, and set a goal with
RViz "2D Goal Pose". Upstream also provides a prebuilt image `ccwssplus/svplan:latest` (5.8 GB).

## Docker (replication)

- `Dockerfile` (root): `ros:humble` + CUDA 12.2 nvcc/cudart from NVIDIA's apt repo, Gazebo/ros2_control
  debs, OSQP/OsqpEigen/LBFGSpp at the README versions; the absolute paths are rewritten with
  `sed` on the in-image copy; `colcon build` with -j3.
- `docker/run_demo.sh` (default CMD): Xvfb + headless `docker/demo.launch.py` (gzserver, no RViz),
  `route_planning`, `control_mpc`, and `docker/demo_monitor.py`, which sends one goal
  (`GOAL_X`/`GOAL_Y`, default (65, 0): a left turn from the start road x=45 into road y=0),
  reports the pipeline stages, checks goal error and a footprint-vs-road margin and prints
  `[demo] RESULT: PASS|FAIL`. The gpu_ray lidar is rendered by Mesa (software) under Xvfb, so the
  demo lowers its resolution (`LIDAR_H_SAMPLES`, `LIDAR_V_SAMPLES`, `LIDAR_RATE`).

```
docker build --progress=plain -t osrr/ccwss-maker__svplan:demo .
docker run --rm --gpus all --cpus=3 -e ROS_DOMAIN_ID=45 --name osrr_svplan osrr/ccwss-maker__svplan:demo
```

GPU is required by `route_planning` (the SDF kernel calls cudaMalloc etc.); there is no CPU path.

Gotchas found while replicating:
- `route_planning` is built with `-march=native`; with apt PCL (built without it) Eigen's alignment
  differs and freeing a `pcl::PointCloud` in `A_Star_Node::Callback` segfaults. The Dockerfile
  strips the flag in the in-image copy.
- Start `route_planning`/`control_mpc` after Gazebo publishes `/odom` (5 s TF wait at startup).
- The LMBM SDF optimisation sometimes returns -1020 (CONSECUTIVEFAIL) and publishes nothing;
  resend the goal (the demo monitor does this, `MAX_ATTEMPTS`).

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/ccwss-maker__svplan:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/ccwss-maker__svplan:demo osrr/ccwss-maker__svplan:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).

# CLAUDE.md

## What this is

Fast-Racing (Han, Wang, Pan, Lin, Xu, Gao, RA-L 2021, arXiv 2105.10276): an SE(3) global trajectory
planner for drone racing. A JPS path through the race gates is turned into a safe flight corridor
(convex polyhedra, DecompROS), and a MINCO/GCOPTER-style trajectory optimisation (L-BFGS, penalty on
the drone's ellipsoidal body inside the corridor, velocity/thrust/body-rate limits) produces a
piecewise-polynomial trajectory that is tracked by a geometric controller in AirSim. Three
Unreal/AirSim tracks are released as binaries (GitHub release v1.0: Zhangjiajie, Urbancity, Moderncity).

## Build

ROS 1 catkin workspace (the authors used Melodic with gcc-8; Noetic works unchanged):

```
catkin_make -DCMAKE_BUILD_TYPE=Release -j3
```

Dependencies: libarmadillo-dev, octomap(_ros/_msgs), mavros + mavros_msgs, tf2_sensor_msgs,
tf2_geometry_msgs, PCL, OpenCV, yaml-cpp. AirLib and rpclib are built from `src/thirdparty`
(`airsim_ros_pkgs/CMakeLists.txt` adds them as subdirectories). `src/CMakeLists.txt` is a committed
symlink to `/opt/ros/melodic/.../toplevel.cmake`; on another distro remove it and let catkin create one.
`plan_manage` has CPU (default) and CUDA versions (`set(ENABLE_CUDA false)` in its CMakeLists).

## Run (upstream)

1. Put the release `settings.json` in `~/Documents/AirSim/`, unzip a track, run `./run.sh -windowed`.
2. `./zhangjiajie.sh` (or `urbancity.sh`, `moderncity.sh`) from the workspace: starts the track
   launch (AirSim bridge + global-map node + waypoint generator + `se3_node`), `traj_server`, `Ctrl`
   and RViz. Click a 3D Nav Goal in RViz to trigger the plan; the goal position is ignored, the
   planner always flies from (0, 0, 1) through all gates to the finish gate.

## Architecture

- `src/plan_manage`: `se3_node_cpu.cpp` (reads gate corners `gateXY`/`goalN` from AirSim over RPC,
  plans on the first waypoint message), `se3_planner.cpp` / `MinCoPlan_CPU.cpp` (JPS -> corridor ->
  `SE3GCOPTER` optimisation; prints "Optimization time usage", "Total Duation"),
  `include/se3gcopter/*.hpp` (optimiser, L-BFGS, trajectory), `misc/<track>_params.yaml`.
- `src/path_searching`: JPS planner on a voxel map built from `/airsim_global_map`.
- `src/airsim_ros_pkgs`: AirSim ROS bridge (`airsim_node`: odometry, IMU, attitude/thrust commands
  from `/setpoint_raw/attitude`) and `airsim_map_node` (point cloud of every `Cube*` scene object,
  0.1 m resolution, published 11 times at 1 Hz).
- `src/utils/traj_server` (polynomial trajectory -> `/position_cmd`), `src/Ctrl` (geometric
  controller -> `mavros_msgs/AttitudeTarget`), `src/sfc` (DecompROS), `src/octomap_server` (copy).
- `src/utils/uav_simulator`: so3 simulator utilities; only `Utils/uav_utils`, `pose_utils`,
  `cmake_utils` are needed with AirSim.

## Docker (replication)

- `Dockerfile` (osrf/ros:noetic-desktop-full): fixes the retired ROS apt source, installs the
  dependencies, builds the workspace with `-j3`, ignores the unused so3 simulator packages and the
  duplicate `odom_visualization`, runs as user `racer`.
- `docker/run_demo.sh`: downloads the track and `settings.json` into `$DATA_DIR` (mount a volume),
  starts the Unreal binary without rendering (`-nullrhi`), `roscore`,
  `docker/launch/racing_headless.launch` (track launch + traj_server + Ctrl, no RViz) and
  `docker/monitor.py`, then prints `[demo] RESULT: PASS|FAIL`.
- `docker/monitor.py`: sends the goal that RViz would send, reads the gate centres and collision
  state from AirSim's msgpack-RPC port, records odometry, and computes race time, gates passed and
  the paper's score (Eq. 38).

```
docker build --progress=plain -t osrr/zju-fast-lab__fast-racing:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=65 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data \
  osrr/zju-fast-lab__fast-racing:demo
```

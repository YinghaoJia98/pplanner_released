---
venue: RAL
year: 2024
repo: YinghaoJia98__pplanner_released
url: https://github.com/YinghaoJia98/pplanner_released
commit: 3e3df19
paper: Portable Planner for Enhancing Ground Robots Exploration Performance in Unstructured Environments
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/demo/run_demo.bash, docker/demo/toy_sim.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: synthetic
demo: pplanner node explores a synthetic 24 m x 24 m walled world, fed by a headless 2-D stand-in for Gazebo + elevation_mapping_cupy (robot-centred 6 m grid_map, TF, cmd_vel integration), 240 s
run_command: docker build --progress=plain -t osrr/yinghaojia98__pplanner_released:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_pplanner osrr/yinghaojia98__pplanner_released:demo
result: partial
result_detail: "240 s autonomous exploration in stand-in simulator: 17 frontier targets selected, 18 paths tracked to the end, 0 Dijkstra failures, 73 m driven, 264 m^2 newly observed (300 of 576 m^2), 0 collisions; paper's Gazebo SMB/Unitree A1 experiments and baseline comparisons not run"
fixes: pplanner_msgs dependency cloned at pinned commit 5af1c74; Gazebo + elevation_mapping_cupy + pplanner_simulator replaced by a headless Python grid_map/TF/cmd_vel simulator; exploration started by calling /start_to_explore (pplanner_ui not needed)
image_size: 4.1 GB
build_minutes: 3
work_minutes: 45
date: "2026-12-14"
---

## Summary

pplanner is a single ROS 1 Noetic C++ node (~12.7k lines) for ground-robot exploration on a
traversability grid map. It builds cleanly in `ros:noetic-ros-base-focal` with apt grid_map / pcl_ros and
the authors' separate `pplanner_msgs` package. The paper's simulation stack (pplanner_simulator with
Gazebo, SuperMegaBot / Unitree A1 + MPC controller, and elevation_mapping_cupy on the GPU) was not
built; instead `docker/demo/toy_sim.py` publishes the same inputs the planner consumes (a
robot-centred 6 m x 6 m `grid_map` on `/elevation_mapping/elevation_map_raw` with elevation /
traversability / step / variance layers, and the `world`->`base_link` TF) from a synthetic walled world,
and integrates the planner's `cmd_vel`. With the upstream `pplanner_settings_simulator.yaml` unchanged,
the planner explores autonomously for the whole 240 s run: 17 frontier targets, 18 completed paths,
73 m driven, 264 m^2 newly observed, no collisions. Result `partial`: the core planner runs end to
end, but in a stand-in simulator, not the paper's Gazebo environments, and no paper numbers are compared.

## Repository

- `src/pplanner.cpp` (class `PPlanner`): grid map -> sparse graph (0.3 m) and rough global graph
  (0.5 m), frontier / bound / obstacle labelling, frontier clustering (union-find), target scoring
  (`explorer.cpp`), Dijkstra planning (Boost Graph, ikd-Tree neighbour search), pure-pursuit tracker
  (`ppath_tracker.cpp`) publishing `cmd_vel`; services `/start_to_explore`, `/stop_exploring`, ...
- `config/*.yaml`, `launch/*.launch` (launch files also include `pplanner_ui`, a separate repo).
- Dependencies in separate repos: `pplanner_msgs` (one msg, one srv), `pplanner_ui`,
  `pplanner_simulator`, `elevation_mapping_cupy` (fork). CMakeLists forces a Debug (-O0) build.
- README states the code is no longer maintained (successor: UFEP).

## Steps

1. Read README, CMakeLists, package.xml, `pplanner_node.cpp` and the main callbacks
   (`traverability_map_Callback`, `iterator_map`, `if_point_internal`, `stdStartToExploreCallback`) to
   find the exact inputs: one GridMap topic with four layers in the world frame, TF world->base_link,
   traversability in [0, 1] (1 = good), frontier = cell with a neighbour outside the local map.
2. `Dockerfile`: `ros:noetic-ros-base-focal` + `ros-noetic-grid-map-{core,msgs,ros}`, `pcl-ros`, `tf`,
   `std-srvs`, `catkin-tools`; `pplanner_msgs` cloned at commit 5af1c74; `catkin build -j3 -p 1`
   (MAKEFLAGS=-j3). Build succeeded at the first attempt (pplanner 30 s; only compiler warnings).
   Runs as non-root user `demo`.
3. `docker/demo/toy_sim.py`: 24 m x 24 m world at 0.08 m with walls, two doorways and boxes;
   publishes the local map at 5 Hz and TF at 50 Hz; unicycle robot (0.25 m collision radius) driven by
   `/smb_velocity_controller/cmd_vel` (the topic from the yaml); writes `summary.txt` and
   `trajectory.csv`.
4. `docker/demo/run_demo.bash`: roscore, `rosparam load` of the upstream simulator yaml, sim, planner,
   waits for the services, calls `/start_to_explore`, runs 240 s, PASS if >= 60 m^2 newly observed,
   0 collisions and the planner still alive.
5. First run (120 s): PASS, but the first `start_to_explore` was triggered too early by a
   `rosservice call --wait` I used as a "wait for service" (error "Could not find the shortest path by
   dijkstra"); replaced with polling `rosservice list` plus 10 s of map updates. Python output was
   buffered (`python3 -u`). Summary of planner events made readable.
6. Final run with defaults (240 s, `--cpus=3`, `NVIDIA_VISIBLE_DEVICES=void`): PASS (below). An earlier
   240 s run gave 246 m^2 / 73.5 m / 0 collisions, so the behaviour is repeatable.

All containers ran with `--cpus=3`; builds used at most 3 parallel jobs.

## Result

```
[demo] calling /start_to_explore
success: True
[demo] exploring for 240 s
[demo] t=10s pose=(-1.04, -0.00, 3.14) dist=1.04 m explored=45.0 m^2 cmds=85 collisions=0
...
[demo] t=200s pose=(8.42, -6.91, -3.13) dist=58.99 m explored=269.5 m^2 cmds=1699 collisions=0
[demo] t=220s pose=(5.42, -8.99, 2.49) dist=64.22 m explored=298.5 m^2 cmds=1851 collisions=0
[demo] t=240s pose=(4.74, -1.17, 2.46) dist=72.38 m explored=300.0 m^2 cmds=2035 collisions=0
[demo] planner events: targets selected=17, paths reached=18, dijkstra failures=0, errors=1
[demo]   pplanner: Update the global_target_id, the global target id is set to 3176.
[demo] summary:
[demo]   distance=73.174
[demo]   explored_area=300.00
[demo]   max_dist_from_start=11.911
[demo]   collisions=0
[demo] newly explored area: 264.00 m^2 (threshold 60), distance 73.174 m, collisions 0, planner alive True
[demo] RESULT: PASS
```

The single planner error was `Vertex with ID [1036] is isolated from the graph` (handled internally).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/YinghaoJia98__pplanner_released.git
cd YinghaoJia98__pplanner_released
docker build --progress=plain -t osrr/yinghaojia98__pplanner_released:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_pplanner osrr/yinghaojia98__pplanner_released:demo
# keep outputs (trajectory.csv, summary.txt, node logs) and shorten the run
mkdir -p out && chmod 777 out
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_DURATION=120 -e DEMO_OUTPUT_DIR=/out \
  -v "$PWD/out":/out osrr/yinghaojia98__pplanner_released:demo
```

## Limitations / notes

- The paper's simulation (pplanner_simulator: Gazebo worlds, SMB wheeled robot and Unitree A1 with an
  MPC controller, elevation_mapping_cupy on the GPU) and real-robot experiments were not reproduced, so
  no exploration-efficiency numbers or comparisons with baselines (e.g. GBPlanner) were checked.
- The stand-in map is perfect (no sensor noise, no occlusion, binary traversability, flat ground);
  the unicycle robot follows `cmd_vel` exactly. Exploration of the 576 m^2 world is not complete in
  240 s (about half observed).
- `pplanner_ui` (RViz panel) is not built; the demo calls the planner's services directly.
- ROS 1 does not use `ROS_DOMAIN_ID`; each container has its own roscore on its own network namespace.
- CPU only; no GPU path is needed by the planner itself.

# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

Chain-SLAM (IROS 2026): a LiDAR-inertial SLAM backend for **online multi-session map alignment and reuse**. The front end is FAST-LIO2 (iEKF + ikd-Tree); the back end is a FAST-LIO-SAM-style GTSAM iSAM2 pose graph with:

- **Map save/load services** – a finished session is saved (`/save_map`, `/save_pose`) and a later session loads it (`/load_map`); loaded keyframes, their loop edges and per-scene ranges are inserted into iSAM2 as separate (prior-anchored) components.
- **GPS-triggered map merge** – when a new keyframe's GNSS fix is within `gpsMapMerge/distance_threshold` of a loaded keyframe, Open3D FPFH + RANSAC (+ PCL ICP) aligns the new session's frame to the loaded map and the RANSAC transform is applied to all new poses.
- **Chained loop closure** (the paper's contribution) – after a direct closure between a new keyframe and a loaded keyframe, a BFS over the stored loop-closure graph finds every loaded keyframe connected to it (from earlier sessions) and adds additional ICP-verified `BetweenFactor`s to them (`loopClosure/add_chained_closures`).

ROS 1 Noetic, single catkin package `fast_lio_sam` in `src/Chain-SLAM`, one node `fastlio_sam_mapping`.

## Layout

```
src/Chain-SLAM/
  src/laserMapping.cpp     main(): params, subscribers, services, main LIO loop, loop-closure thread
  src/lio_frontend.cpp     FAST-LIO2 measurement model (h_share_model), IMU_Processing.hpp, preprocess.cpp
  src/pose_graph.cpp       keyframe selection, iSAM2 factors (odom, loop, GNSS, XY/reference prior)
  src/loop_closure.cpp     pose-based / 2D-GNSS candidate search, ICP, direct + chained closures (BFS)
  src/gps_map_merge.cpp    GNSS-triggered Open3D FPFH/RANSAC merge of a new session into a loaded map
  src/map_io_services.cpp  /save_pose, /save_map (keyframes/, transformations.pcd, loop_closures.txt,
                           scene_index_map.txt, keyframe_gnss.txt), /load_map
  config/*.yaml            MARS (Velodyne-128, 3 run modes) and NCLT (HDL-32E) configs
  launch/*.launch          mapping_velodyne128_mars.launch, nclt.launch (both open rviz by default)
docker/                    upstream: Dockerfile (Noetic + GTSAM 4.0.3), run.sh, install_open3d.sh, build_ws.sh
```

Inputs: `sensor_msgs/PointCloud2` (Velodyne fields x,y,z,intensity,`time` in **microseconds**, ring), `sensor_msgs/Imu`, `sensor_msgs/NavSatFix` (topics from `common/*_topic`). Logs go to `src/Chain-SLAM/Log/<log_subfolder>/`.

## Build / run (upstream workflow)

```bash
docker build -t chainslam_ros1:latest docker/
./docker/run.sh                       # interactive container, X11, repo bind-mounted
./docker/install_open3d.sh            # inside: Open3D 0.15.1 from source (libstdc++ ABI)
./docker/build_ws.sh                  # inside: clones livox_ros_driver (+ Livox-SDK), catkin_make
source devel/setup.bash
roslaunch fast_lio_sam nclt.launch log_subfolder:=scene_0      # terminal 1
rosservice call /load_map "source: '<prev map dir>'"            # terminal 2 (sessions >= 1)
rosbag play scene_0.bag                                          # terminal 3
rosservice call /save_pose "resolution: 0.0
destination: '<out dir>'"; rosservice call /save_map "resolution: 0.0
destination: '<out dir>'"
```

The MARS/NCLT bags referenced in the README are not public yet (placeholder links; the HF dataset `ai4ce/Chain-SLAM` returns 401).

## Docker replication demo

Added (untracked) files: `docker/Dockerfile.demo`, `docker/demo/`.

```bash
docker build --progress=plain -t osrr/ai4ce__chain-slam:upstream docker/
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/ai4ce__chain-slam:demo .
docker run --rm --name osrr_chainslam osrr/ai4ce__chain-slam:demo        # prints [demo] RESULT: PASS|FAIL
```

- `Dockerfile.demo` layers on the upstream image and runs the upstream `install_open3d.sh` (with `SUDO=command`) and `build_ws.sh` non-interactively.
- `docker/demo/make_synthetic_bags.py` generates 3 synthetic sessions (box-world raycast 32-beam LiDAR with per-point time / motion distortion, 200 Hz IMU, 10 Hz GNSS) on a circular road; each session starts at a different point/heading, so it lives in its own odometry frame.
- `docker/demo/run_demo.bash` runs the README's chaining loop headlessly (ROS master on port 11385): session k loads `map_0+..+(k-1)`, plays its bag, saves `map_0+..+k` to `/demo_out`.
- `docker/demo/eval_demo.py` checks the final map: 3 scenes, map merge applied in sessions 1 and 2, chained closures > 0, multi-session ATE RMSE (one SE(3) alignment for all sessions) < 1 m.
- `docker/demo/synthetic_demo.yaml` is `config/velodyne32_nclt.yaml` with demo changes marked `[demo]`; `synthetic_demo.launch` is `nclt.launch` without rviz.
- CPU only; no GPU path or need.
- Gotcha: `loopFindNearKeyframes(key ± historyKeyframeSearchNum)` uses keyframe *indices*, so for the first N keyframes of a new session the "current" submap also contains the last loaded keyframes (other session, other frame). With the NCLT value N=20 this made RANSAC produce near-identity / wrong merges on the short synthetic sessions (ATE 23 m); the demo config uses N=8 and `ransac_fitness_threshold: 0.6`.

---
venue: IROS
year: 2026
repo: ai4ce__Chain-SLAM
url: https://github.com/ai4ce/Chain-SLAM
commit: 225a3e8
paper: "Chain-SLAM: Globally Consistent Backend for Multi-Session LiDAR SLAM via Chained Loop Closure"
languages: C++
ros: ROS 1 Noetic
upstream_docker: Dockerfile works (base env only; Open3D + catkin build are manual in-container scripts, run non-interactively in Dockerfile.demo)
replication_files: CLAUDE.md, docker/Dockerfile.demo, docker/demo/make_synthetic_bags.py, docker/demo/run_demo.bash, docker/demo/eval_demo.py, docker/demo/synthetic_demo.yaml, docker/demo/synthetic_demo.launch
base_image: osrr/ai4ce__chain-slam:upstream (upstream docker/Dockerfile, FROM osrf/ros:noetic-desktop-full)
gpu_required: "no"
data: synthetic (3 generated sessions LiDAR+IMU+GNSS, ~0.8 GB of bags baked into the image; MARS/NCLT bags not published)
demo: "3-session chained mapping (README pipeline, headless): load previous map, play bag, GPS-triggered FPFH/RANSAC merge, direct + chained loop closures, save; ATE vs ground truth"
run_command: docker build -t osrr/ai4ce__chain-slam:upstream docker/ && docker build -f docker/Dockerfile.demo -t osrr/ai4ce__chain-slam:demo . && docker run --rm --name osrr_chainslam osrr/ai4ce__chain-slam:demo
result: partial
result_detail: "synthetic 3 sessions: 202 keyframes, map merge in sessions 1&2, 94 direct + 39 chained closures, multi-session ATE RMSE 0.385 m -> [demo] RESULT: PASS; paper datasets (MARS/NCLT bags) unavailable"
fixes: build_ws.sh set -u fails sourcing setup.bash without ROS_MASTER_URI (ENV set); install_open3d.sh needs SUDO=command as root; headless launch without rviz; synthetic data generator since dataset links are placeholders/HF 401; demo config historyKeyframeSearchNum 20->8 and RANSAC fitness 0.5->0.6 to avoid cross-session submap contamination
image_size: 6.83 GB (upstream 4.76 GB)
build_minutes: 25
work_minutes: 85
date: "2026-12-05"
---

## Summary

Chain-SLAM (FAST-LIO2 front end + GTSAM iSAM2 back end with map save/load, GPS-triggered Open3D FPFH/RANSAC map merge and *chained* loop closures) builds cleanly with the upstream Docker environment plus the upstream in-container scripts (Open3D 0.15.1 from source, Livox driver/SDK auto-clone, catkin_make). The paper's MARS/NCLT ROS bags are not available (README links are `example.com` placeholders, the HF dataset `ai4ce/Chain-SLAM` returns 401), so the demo uses a synthetic 3-session dataset generated in the image. The full README chaining pipeline (session k loads map of sessions 0..k-1, plays its bag, saves the merged map) runs headless and self-terminates in ~3.5 min; the final map aligns all three sessions to 0.385 m ATE RMSE, with 39 chained closures. Marked `partial` because the paper's own datasets / numbers could not be reproduced.

## Repository

- ROS 1 catkin package `fast_lio_sam` (`src/Chain-SLAM`), node `fastlio_sam_mapping`; services `/save_map`, `/save_pose`, `/load_map`.
- Upstream `docker/`: `Dockerfile` (Noetic desktop-full + GTSAM 4.0.3), `run.sh` (interactive X11 container), `install_open3d.sh`, `build_ws.sh` (run manually inside the container).
- Configs for MARS (Velodyne-128, 3 run modes) and NCLT (HDL-32E); launch files open rviz.
- No tests, no sample data; no neural networks.

## Steps

1. Built upstream `docker/Dockerfile` as `osrr/ai4ce__chain-slam:upstream` -> OK (~4 min, GTSAM 4.0.3).
2. `docker/Dockerfile.demo` on top: runs `install_open3d.sh` with `SUDO=command` (its `install_deps_ubuntu.sh` uses sudo; running as root, no sudo) -> Open3D 0.15.1 built OK (~7 min).
3. `build_ws.sh` failed immediately: `/opt/ros/noetic/etc/catkin/profile.d/10.roslaunch.sh: line 3: ROS_MASTER_URI: unbound variable` (script uses `set -u`, non-interactive build has no ROS_MASTER_URI). Fix: `ENV ROS_MASTER_URI=http://localhost:11385` before the step. Then livox_ros_driver (auto-clones and builds Livox-SDK) and `fast_lio_sam` built (only deprecation warnings).
4. Data: no public bags -> wrote `docker/demo/make_synthetic_bags.py`: box/pole world raycast by a 32-beam, 720-column LiDAR (per-point `time` in microseconds as the Velodyne handler expects, motion distortion), 200 Hz IMU (consistent specific force / yaw rate, noise), 10 Hz NavSatFix; 3 sessions of 53 s / 220 m (~1.4 laps of a 25 m-radius loop) starting at 0/120/240 deg so each session has a different odometry frame. Ground truth written per session.
5. `run_demo.bash` reproduces the README "Chaining multiple scenes" loop headlessly (roscore on port 11385, `synthetic_demo.launch` = nclt.launch without rviz, `rosservice call /load_map`, `rosbag play`, `/save_pose`, `/save_map`). `eval_demo.py` parses `transformations.pcd`, scene index, loop edges and logs; ATE uses ONE SE(3) alignment across all sessions.
6. First run: everything executed (merges applied, closures) but `[demo] multi-session ATE RMSE 22.892 m` -> FAIL. Log showed `RANSAC ... fitness 1.0000 ... Rejected: RANSAC transform too close to identity` and later a wrong merge accepted at fitness 0.57. Cause: `loopFindNearKeyframes` gathers keyframes by index `key ± historyKeyframeSearchNum`, so the first 20 keyframes of a new session include the last loaded keyframes (other session's frame) in the "current" submap. Fix in demo config only: `historyKeyframeSearchNum` 20 -> 8, `gpsMapMerge/ransac_fitness_threshold` 0.5 -> 0.6. Also `loopClosureFrequency` 1.0, `historyKeyframeSearchTimeDiff` 20 s, `blind` 1, zero extrinsic, `max_ini_count` 20 for the synthetic sensor.
7. Second run (config mounted) PASS; rebuilt image with final config and re-ran the default command: PASS.

## Result

```
[demo] session 0: 0 map merge(s), 13 direct closure(s), 0 chained closure(s)
[demo] /load_map map_0
[demo] session 1: 1 map merge(s), 41 direct closure(s), 8 chained closure(s)
[demo] /load_map map_0+1
[demo] session 2: 1 map merge(s), 40 direct closure(s), 31 chained closure(s)
[demo] final map: 202 keyframes, 3 scenes, 137 loop-closure edges (direct + chained)
[demo]   session 0:  66 keyframes, ATE RMSE 0.328 m, max 0.903 m
[demo]   session 1:  68 keyframes, ATE RMSE 0.407 m, max 1.892 m
[demo]   session 2:  68 keyframes, ATE RMSE 0.411 m, max 2.507 m
[demo] multi-session ATE RMSE (single SE3 alignment over all sessions): 0.385 m (max 2.507 m)
[demo] ok   GPS-triggered FPFH/RANSAC map merge applied in every session after the first
[demo] ok   chained loop closures were added (39)
[demo] ok   multi-session ATE RMSE 0.385 m < 1.0 m
[demo] RESULT: PASS
```
Node log excerpt (session 2): `[GPS_MAP_MERGE] Applied transform to 9 new keyframes ... kf 142 <-> 91 ... fitness=0.648`, `[LOOP_CLOSURE] Direct: 150<->47`, `Chained: 150<->0`, `Chained: 150<->99`. Per-keyframe runtime (session 2): avg 25.9 ms total (frontend 6.6 ms), ~280 MB RSS. Wall time ~3.5 min.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ai4ce__Chain-SLAM.git
cd ai4ce__Chain-SLAM
docker build --progress=plain -t osrr/ai4ce__chain-slam:upstream docker/
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/ai4ce__chain-slam:demo .
docker run --rm --name osrr_chainslam osrr/ai4ce__chain-slam:demo
# keep maps/poses/logs:  -v $PWD/demo_out:/demo_out
```

## Limitations / notes

- Paper datasets (MARS multi-traversal, NCLT pre-converted bags) not available -> no reproduction of the paper's numbers; only synthetic data (flat world, planar circular motion, ideal IMU/GNSS).
- Demo config deviates from `velodyne32_nclt.yaml` (marked `[demo]`). The index-window issue in `loopFindNearKeyframes` (cross-session submap contamination for the first `historyKeyframeSearchNum` keyframes of a new session) is upstream behaviour; with the NCLT default (20) the short synthetic sessions merged wrongly.
- CPU only; no GPU path or need. rviz disabled. Upstream `run.sh` (interactive, `--privileged`, host mounts) not used.
- Builds take ~25 min (GTSAM + Open3D from source); image 6.83 GB including ~0.8 GB synthetic bags.

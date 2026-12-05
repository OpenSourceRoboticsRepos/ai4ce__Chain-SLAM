#!/usr/bin/env bash
# Chain-SLAM headless multi-session demo (replication).
#
# Follows the README pipeline ("Chaining multiple scenes") without rviz:
#   scene 0: launch node -> play bag -> /save_pose + /save_map  -> map_0
#   scene 1: launch node -> /load_map map_0     -> play -> save -> map_0+1
#   scene 2: launch node -> /load_map map_0+1   -> play -> save -> map_0+1+2
# then evaluates the final multi-session map against the synthetic ground truth
# (docker/demo/eval_demo.py) and prints "[demo] RESULT: PASS|FAIL".
set -uo pipefail

WS=/root/chain_slam_ws
DATA=${DATA:-/data/synthetic}
OUT=${OUT:-/demo_out}
PORT=${ROS_PORT:-11385}
N_SESSIONS=${N_SESSIONS:-3}
SETTLE=${SETTLE:-10}       # seconds to let loop-closure thread finish after playback

export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOME=${OUT}/ros_home
mkdir -p "${OUT}" "${ROS_HOME}"
source /opt/ros/noetic/setup.bash
source ${WS}/devel/setup.bash

if [ ! -f "${DATA}/session_0.bag" ]; then
  echo "[demo] generating synthetic bags in ${DATA}"
  python3 ${WS}/docker/demo/make_synthetic_bags.py "${DATA}" --sessions ${N_SESSIONS}
fi

roscore -p ${PORT} > ${OUT}/roscore.log 2>&1 &
ROSCORE_PID=$!
cleanup() { kill ${NODE_PID:-} 2>/dev/null; kill ${ROSCORE_PID} 2>/dev/null; wait 2>/dev/null; }
trap cleanup EXIT
for i in $(seq 1 30); do rosparam list >/dev/null 2>&1 && break; sleep 1; done

prev=""
name=""
for k in $(seq 0 $((N_SESSIONS-1))); do
  if [ -z "${name}" ]; then name="map_${k}"; else name="${name}+${k}"; fi
  echo "[demo] ===== session ${k} -> ${OUT}/${name} ====="
  roslaunch ${WS}/docker/demo/synthetic_demo.launch log_subfolder:=scene_${k} > ${OUT}/session_${k}.log 2>&1 &
  NODE_PID=$!
  for i in $(seq 1 60); do rosservice list 2>/dev/null | grep -q /load_map && break; sleep 1; done
  if [ -n "${prev}" ]; then
    echo "[demo] /load_map ${prev}"
    rosservice call /load_map "source: '${OUT}/${prev}'" | head -c 400; echo
  fi
  echo "[demo] playing ${DATA}/session_${k}.bag"
  rosbag play -q "${DATA}/session_${k}.bag"
  sleep ${SETTLE}
  mkdir -p ${OUT}/${name}
  rosservice call /save_pose "resolution: 0.0
destination: '${OUT}/${name}'" >/dev/null
  rosservice call /save_map "resolution: 0.0
destination: '${OUT}/${name}'" >/dev/null
  kill -INT ${NODE_PID}; wait ${NODE_PID} 2>/dev/null; NODE_PID=""
  echo "[demo] session ${k}: $(grep -c 'GPS_MAP_MERGE\] Applied' ${OUT}/session_${k}.log) map merge(s), $(grep -c '\[LOOP_CLOSURE\] Direct' ${OUT}/session_${k}.log) direct closure(s), $(grep -c '\[LOOP_CLOSURE\] Chained' ${OUT}/session_${k}.log) chained closure(s)"
  prev=${name}
done

python3 ${WS}/docker/demo/eval_demo.py --map "${OUT}/${prev}" --gt "${DATA}" --logs "${OUT}" --sessions ${N_SESSIONS}

#!/bin/bash
# OSRR replication demo for skimap_ros (headless, self-terminating).
#  1) ROS: roscore on port 11300+ROS_DOMAIN_ID, skimap_live (upstream node, RViz removed)
#     fed with a TUM RGB-D sequence by docker/tum_player.py (sample tiago_lar.bag is gone).
#  2) Benchmark (paper Figs. 7-10): SkiMap vs OctoMap vs PCL kd-tree on the same sequence.
# Env: TUM_DIR (default: first /data/rgbd_dataset_*; downloaded if absent),
#      BENCH_STEP (default 5), BENCH_FRAMES (default 0 = all), SKIP_BENCH=1, SKIP_ROS=1
source /opt/ros/kinetic/setup.bash
source /catkin_ws/devel/setup.bash
set -u
DOMAIN=${ROS_DOMAIN_ID:-0}
export ROS_MASTER_URI=http://localhost:$((11300 + DOMAIN))
export ROS_HOSTNAME=localhost
TUM_DIR=${TUM_DIR:-$(ls -d /data/rgbd_dataset_* 2>/dev/null | head -1)}
if [ -z "$TUM_DIR" ] || [ ! -f "$TUM_DIR/groundtruth.txt" ]; then
  echo "[demo] no TUM sequence in /data, downloading freiburg3_long_office_household (1.48 GB)"
  /catkin_ws/src/skimap_ros/docker/fetch_tum.sh /data || { echo "[demo] RESULT: FAIL (no data)"; exit 1; }
  TUM_DIR=/data/rgbd_dataset_freiburg3_long_office_household
fi
echo "[demo] dataset: $TUM_DIR"
ROS_OK=1; BENCH_OK=1
if [ "${SKIP_ROS:-0}" != 1 ]; then
  roscore -p $((11300 + DOMAIN)) > /tmp/roscore.log 2>&1 &
  CORE=$!
  sleep 4
  roslaunch skimap_ros skimap_live_headless.launch > /tmp/skimap_live.log 2>&1 &
  LAUNCH=$!
  sleep 3
  python /catkin_ws/src/skimap_ros/docker/tum_player.py "$TUM_DIR" 10 60 2 || ROS_OK=0
  kill -INT $LAUNCH 2>/dev/null; sleep 2; kill -INT $CORE 2>/dev/null; wait 2>/dev/null
  echo "[demo] skimap_live integration times (first/last 3):"
  grep "Time for Integration" /tmp/skimap_live.log | head -3
  grep "Time for Integration" /tmp/skimap_live.log | tail -3
  N=$(grep -c "Time for Integration" /tmp/skimap_live.log)
  echo "[demo] skimap_live integrated $N frames"
  [ "$N" -gt 0 ] || ROS_OK=0
fi
if [ "${SKIP_BENCH:-0}" != 1 ]; then
  /catkin_ws/build_bench/skimap_bench "$TUM_DIR" ${BENCH_STEP:-5} ${BENCH_FRAMES:-0} 8.0 /tmp/bench.csv || BENCH_OK=0
  [ -d /out ] && cp /tmp/bench.csv /out/ 2>/dev/null
fi
if [ $ROS_OK = 1 ] && [ $BENCH_OK = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL (ros=$ROS_OK bench=$BENCH_OK)"; exit 1; fi

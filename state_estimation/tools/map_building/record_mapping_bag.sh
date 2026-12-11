#!/bin/bash
# Record what Cartographer (or slam_toolbox) needs to build a map offline, plus simulator ground truth
# for SCORING only (map_error.py / calib_err-style checks; never used to build the map).
#
#   record_mapping_bag.sh TRACK SECONDS [OUT_DIR]
#     TRACK    name used in the bag folder, e.g. compete / practice / car
#     SECONDS  record duration (~4 laps at the 0.2 cap: 38 s/lap on compete -> 180)
#   -> OUT_DIR/TRACK_YYYYmmdd_HHMMSS/  (mcap, default OUT_DIR ~/ws/bags)
#
# Start it BEFORE race.sh: a new ROS process during a race stalls the AutoDRIVE bridge for ~330 ms.
# The recorder waits for the topics to appear.
TRACK=${1:?track name}; SECS=${2:?seconds}; OUT=${3:-$HOME/ws/bags}
mkdir -p "$OUT"
NAME="$OUT/${TRACK}_$(date +%Y%m%d_%H%M%S)"
TOPICS=(/scan /odom /early_fusion/odom /tf_static
        /autodrive/roboracer_1/imu
        /autodrive/roboracer_1/odom)          # ground truth: scoring only
echo "recording ${TOPICS[*]} for $SECS s -> $NAME"
timeout -s INT "$SECS" ros2 bag record -s mcap -o "$NAME" "${TOPICS[@]}"
ros2 bag info "$NAME" | sed -n '1,40p'

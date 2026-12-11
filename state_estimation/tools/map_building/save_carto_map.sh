#!/bin/bash
# Save the map of a RUNNING Cartographer mapping session properly, in the race map format.
#
#   save_carto_map.sh NAME [OUT_DIR]        (default OUT_DIR ~/ws/phase3/NAME, what gen_raceline.sh reads)
#
# 1. /finish_trajectory  -> Cartographer runs its final global optimization (loop closures of the last lap
#                           are applied; the global_planner button only grabs the live /map, without this)
# 2. /write_state        -> NAME.pbstream (keep it: Cartographer localization and re-exports need it)
# 3. pbstream -> occupancy grid at 0.05 m -> carto_to_racemap.py -> NAME.png/.yaml + pf_map.png
# Then install + raceline:  gen_raceline.sh NAME <existing map to copy sector files from>
# Calling services starts a new ROS process (bridge stall ~330 ms in the sim): stop the car first.
set -e
NAME=${1:?map name}; OUT=${2:-$HOME/ws/phase3/$NAME}
source /opt/ros/jazzy/setup.bash
mkdir -p "$OUT"; OUT=$(readlink -f "$OUT")
HERE=$(dirname "$(readlink -f "$0")")
echo "finishing trajectory 0 (final optimization, can take ~10 s)..."
timeout 60 ros2 service call /finish_trajectory cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}" | tail -2
timeout 60 ros2 service call /write_state cartographer_ros_msgs/srv/WriteState \
  "{filename: '$OUT/$NAME.pbstream', include_unfinished_submaps: true}" | tail -2
/opt/ros/jazzy/lib/cartographer_ros/cartographer_pbstream_to_ros_map -pbstream_filename "$OUT/$NAME.pbstream" \
  -map_filestem "$OUT/carto_raw" -resolution 0.05 > /dev/null 2>&1
python3 "$HERE/carto_to_racemap.py" "$OUT/carto_raw.yaml" "$OUT" "$NAME"
echo "next: $HERE/gen_raceline.sh $NAME <map to copy ot_sectors/speed_scaling from>"

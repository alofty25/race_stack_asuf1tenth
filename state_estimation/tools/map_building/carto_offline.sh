#!/bin/bash
# Build a Cartographer map offline from a recorded bag and score it - tune a mapping config in ~1 minute
# without the simulator.
#
#   carto_offline.sh BAG CONFIG.lua OUT_DIR [REF.yaml] [ODOM_TOPIC]
#     BAG         bag folder from record_mapping_bag.sh
#     CONFIG.lua  Cartographer config (any folder; map_builder.lua etc. come from the install)
#     OUT_DIR     gets map.pbstream, map.yaml/.png and (with REF) overlay.png + score.txt
#     REF.yaml    reference map for map_error.py (e.g. maps/iros_2026_compete_gt/iros_2026_compete_gt.yaml)
#     ODOM_TOPIC  odometry fed to Cartographer as "odom" (default /odom)
#   env SKIP=S  ignore the first S seconds of the bag (e.g. the car standing at the start)
#
# cartographer_offline_node runs the final global optimization before writing the state, which is what
# a properly saved live map gets from /finish_trajectory (see save_carto_map.sh).
set -e
BAG=$(readlink -f "${1:?bag}"); CFG=$(readlink -f "${2:?config lua}"); OUT=${3:?out dir}; REF=$4; ODOM=${5:-/odom}
source /opt/ros/jazzy/setup.bash
mkdir -p "$OUT"; OUT=$(readlink -f "$OUT")
LIB=/opt/ros/jazzy/lib/cartographer_ros
SECONDS=0
"$LIB/cartographer_offline_node" \
  -configuration_directory "$(dirname "$CFG")" -configuration_basenames "$(basename "$CFG")" \
  -bag_filenames "$BAG" -save_state_filename "$OUT/map.pbstream" -skip_seconds "${SKIP:-0}" \
  --ros-args -r odom:="$ODOM" -p use_sim_time:=true > "$OUT/offline.log" 2>&1 \
  || { tail -20 "$OUT/offline.log"; exit 1; }
"$LIB/cartographer_pbstream_to_ros_map" -pbstream_filename "$OUT/map.pbstream" \
  -map_filestem "$OUT/map" -resolution 0.05 >> "$OUT/offline.log" 2>&1
echo "built $OUT/map.yaml in ${SECONDS}s ($(basename "$CFG"), odom $ODOM)"
if [ -n "$REF" ]; then
  python3 "$(dirname "$(readlink -f "$0")")/map_error.py" "$OUT/map.yaml" "$REF" --png "$OUT/overlay.png" | tee "$OUT/score.txt"
fi

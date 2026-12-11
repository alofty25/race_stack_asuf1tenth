#!/bin/bash
# slam_toolbox (sync mapping) on a recorded bag, for comparison with carto_offline.sh. Map -> OUT/map.yaml,
# race-format map -> OUT/race/, score vs REF if given. Do NOT run during a race (new ROS processes stall the bridge).
#   slam_toolbox_offline.sh BAG OUT [REF.yaml] [ODOM_TOPIC]     env: CFG (params yaml), RATE (1), DOMAIN (77),
#   STB_ROOT (slam_toolbox install prefix; default /opt/ros/jazzy, or ~/ws/debs/root/opt/ros/jazzy if unpacked
#   there with `apt-get download ros-jazzy-slam-toolbox && dpkg -x ...` - no sudo needed), LIDAR_X (0.2733)
set -e
BAG=$1; OUT=$2; REF=$3; ODOM=${4:-/odom}
[ -z "$OUT" ] && { sed -n 2,6p "$0"; exit 1; }
HERE=$(cd "$(dirname "$0")" && pwd)
source /opt/ros/jazzy/setup.bash
STB_ROOT=${STB_ROOT:-$( [ -x /opt/ros/jazzy/lib/slam_toolbox/sync_slam_toolbox_node ] && echo /opt/ros/jazzy || echo $HOME/ws/debs/root/opt/ros/jazzy )}
export LD_LIBRARY_PATH=$STB_ROOT/lib:$LD_LIBRARY_PATH AMENT_PREFIX_PATH=$STB_ROOT:$AMENT_PREFIX_PATH
export ROS_DOMAIN_ID=${DOMAIN:-77}
mkdir -p "$OUT"; rm -f "$OUT"/map.*
$STB_ROOT/lib/slam_toolbox/sync_slam_toolbox_node --ros-args --params-file ${CFG:-$HERE/slam_toolbox_mapping.yaml} \
  -p use_sim_time:=true > "$OUT/slam_toolbox.log" 2>&1 &
SP=$!
python3 $HERE/slam_toolbox_helper.py "$OUT" --lidar-x ${LIDAR_X:-0.2733} --ros-args -p use_sim_time:=true -r /odom:=$ODOM \
  > "$OUT/helper.log" 2>&1 &
HP=$!
for i in $(seq 60); do grep -q ready "$OUT/helper.log" && break; sleep 1; done
grep -q ready "$OUT/helper.log" || { cat "$OUT/helper.log"; kill -9 $HP $SP; exit 1; }
ros2 bag play "$BAG" --clock 100 -r ${RATE:-1} --topics /scan $ODOM --remap /tf:=/bag_tf > "$OUT/play.log" 2>&1
sleep 8                      # last map update (map_update_interval 2 s); the helper writes every update
kill -9 $HP $SP 2>/dev/null || true
[ -f "$OUT/map.yaml" ] || exit 1
python3 $HERE/carto_to_racemap.py "$OUT/map.yaml" "$OUT/race" race > /dev/null
if [ -n "$REF" ]; then
  python3 $HERE/map_error.py "$OUT/race/race.yaml" "$REF" --quiet --png "$OUT/overlay.png"
fi

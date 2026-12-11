#!/bin/bash
# Run Cartographer MAPPING next to a normal race (SIMULATOR TEST): the car drives on SynPF + an existing
# map while Cartographer builds a new map from the same /scan and /odom. Its TF goes to /carto/tf so it
# cannot fight SynPF's map->odom. Save with save_carto_map.sh NAME before stopping the race.
#
#   carto_shadow_mapping.sh [LUA_DIR]       (default: stack_master/config/AUTODRIVE, f110_2d.lua)
#
# Start it once race.sh reports the bridge listening (race.sh stops every ROS process while starting) and before the
# simulator connects (a new ROS process during the race stalls the bridge ~330 ms).
source /opt/ros/jazzy/setup.bash; source ~/ws/install/setup.bash
CFG=${1:-$(ros2 pkg prefix stack_master)/share/stack_master/config/AUTODRIVE}
exec /opt/ros/jazzy/lib/cartographer_ros/cartographer_node -configuration_directory "$CFG" \
  -configuration_basename f110_2d.lua --minloglevel 2 \
  --ros-args -r __node:=cartographer_node -r /tf:=/carto/tf -r odom:=/odom

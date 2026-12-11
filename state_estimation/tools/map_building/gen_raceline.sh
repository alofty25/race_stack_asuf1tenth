# usage: gen_raceline.sh NEWNAME OLDNAME [REVERSE True/False] [SAFETY_WIDTH m]
# Installs the map built by build_gt_map.py or save_carto_map.sh (in ~/ws/phase3/NEWNAME/, or env MAPSRC) into stack_master/maps/NEWNAME
# (sector files copied from OLDNAME) and runs the global planner on the saved map (no driving needed).
set -e
source ~/ws/install/setup.bash
SRC=~/ws/src/race_stack/supervisor/stack_master/maps
N=$1; O=$2; REV=${3:-False}; SW=${4:-0.5}; MAPSRC=${MAPSRC:-~/ws/phase3/$N}
mkdir -p $SRC/$N
cp $MAPSRC/$N.png $MAPSRC/$N.yaml $MAPSRC/pf_map.png $SRC/$N/
cp $SRC/$O/ot_sectors.yaml $SRC/$O/speed_scaling.yaml $SRC/$N/
cd ~/ws/phase3
sed -e "s/reverse_mapping: .*/reverse_mapping: $REV/" \
    -e "s/^\( *safety_width\): .*/\1: $SW/" -e "s/^\( *safety_width_sp\): .*/\1: $SW/" \
    ~/ws/src/race_stack/supervisor/stack_master/config/global_planner/global_planner_params.yaml > ~/ws/phase3/gp_params.yaml
rm -f $SRC/$N/global_waypoints.json
MPLBACKEND=Agg timeout 300 ros2 run global_planner global_planner --ros-args -r __node:=global_planner \
  --params-file ~/ws/phase3/gp_params.yaml \
  -p map_name:=$N -p create_map:=false -p map_editor:=true > ~/ws/phase3/planner_$N.log 2>&1 &
PID=$!
for i in $(seq 150); do [ -s $SRC/$N/global_waypoints.json ] && break; kill -0 $PID 2>/dev/null || break; sleep 2; done
sleep 2; kill $PID 2>/dev/null || true
grep -c "Centerline flipped" ~/ws/phase3/planner_$N.log || true
ls -la $SRC/$N/global_waypoints.json

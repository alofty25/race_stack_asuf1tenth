# usage: gen_raceline_dir.sh NEWNAME OLDNAME SAFETY_WIDTH
# Regenerates the raceline of map NEWNAME until its direction (CW/CCW) matches OLDNAME's raceline:
# the global planner's direction choice is not stable between runs.
HERE=$(cd "$(dirname "$0")" && pwd)
M=~/ws/src/race_stack/supervisor/stack_master/maps
WANT=$(python3 -I $HERE/raceline_dir.py $M/$2/global_waypoints.json)
for REV in False True False True; do
  bash $HERE/gen_raceline.sh $1 $2 $REV $3 >/dev/null
  GOT=$(python3 -I $HERE/raceline_dir.py $M/$1/global_waypoints.json)
  echo "reverse_mapping=$REV -> $GOT (want $WANT)"
  [ "$GOT" = "$WANT" ] && break
done

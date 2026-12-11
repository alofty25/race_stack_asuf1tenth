#!/bin/bash
# ---------------------------------------------------------------------------
#  race.sh — start the ASUF1tenth race stack + AutoDRIVE simulator in one go
#
#  Install: cp state_estimation/tools/race/race.sh ~/ws/race.sh && chmod +x ~/ws/race.sh
#  Usage:  ~/ws/race.sh [options]
#    --compete       IROS 2026 competition track: compete simulator build +
#                    map iros_2026_compete (default is the practice track)
#    --map NAME      map in stack_master/maps   (default: iros_2026_gt with synpf,
#                    iros_2026 with slam; _compete variants with --compete)
#    --ctrl ALGO     controller: PP or MAP            (default: PP)
#    --loc ALGO      localization: synpf or slam (Cartographer)  (default: synpf)
#    --no-race       only base system + sim (drive yourself, e.g. keyboard)
#    --no-sim        don't auto-open the Windows simulator
#    --no-autoconnect  don't click Connect in the simulator window (sim_connect.ps1)
#    --rviz          also open RViz
#    --shadow        with --loc slam: also run SynPF isolated (compare: tools/evaluation/loc_compare.py)
#    --sim-dir DIR   folder holding iros2026_practice/ and iros2026_compete/
#                    (WSL path; default $AUTODRIVE_DIR or /mnt/c/AutoDRIVE)
#    -h | --help
#
#  Environment: RACE_WS (colcon workspace, default ~/ws), AUTODRIVE_DIR.
#  Ctrl+C stops the whole stack. The simulator window stays open. The script
#  connects it by itself: sim_connect.ps1 types IP/port and clicks Connect.
#  Logs: $RACE_WS/logs/
# ---------------------------------------------------------------------------
MAP=iros_2026
CTRL=PP
LOC=synpf
RACE=1
OPEN_SIM=1
RVIZ=0
AUTOCONNECT=1
SHADOW=False
TRACK=practice
MAP_SET=0
WS=${RACE_WS:-$HOME/ws}
SIM_DIR=${AUTODRIVE_DIR:-/mnt/c/AutoDRIVE}

while [ $# -gt 0 ]; do
  case "$1" in
    --compete) TRACK=compete ;;
    --map) MAP="$2"; MAP_SET=1; shift ;;
    --ctrl) CTRL="$2"; shift ;;
    --loc) LOC="$2"; shift ;;
    --no-race) RACE=0 ;;
    --no-sim) OPEN_SIM=0 ;;
    --no-autoconnect) AUTOCONNECT=0 ;;
    --rviz) RVIZ=1 ;;
    --shadow) SHADOW=True ;;
    --sim-dir) SIM_DIR="$2"; shift ;;
    -h|--help) sed -n '2,25p' "$0"; exit 0 ;;
    *) echo "unknown option: $1 (try --help)"; exit 1 ;;
  esac
  shift
done
LOGS=$WS/logs

# simulator build + default map per track (both from AutoDRIVE release 2026-iros)
SIM_EXE="${SIM_DIR}/iros2026_${TRACK}/autodrive_simulator/AutoDRIVE Simulator.exe"
if [ $TRACK = compete ] && [ $MAP_SET = 0 ]; then MAP=iros_2026_compete; fi
# Phase 3 maps (built from ground-truth scans, ~3 cm accurate) for SynPF. Cartographer needs the
# original maps: only they have a .pbstream.
if [ $MAP_SET = 0 ] && [ $LOC = synpf ]; then MAP=${MAP}_gt; fi

c_ok="\e[32m"; c_warn="\e[33m"; c_info="\e[36m"; c_off="\e[0m"
say() { echo -e "${c_info}[race]${c_off} $*"; }

stop_all() {
  # bracket trick so pkill does not match this script itself
  pkill -INT -f '[r]os2 launch' 2>/dev/null; sleep 2
  pkill -f '[r]os-args' 2>/dev/null
  # the AutoDRIVE bridge (gevent server) ignores SIGINT/SIGTERM -> force-kill leftovers
  for _ in 1 2 3 4 5; do pgrep -f '[r]os-args' >/dev/null || break; sleep 1; done
  pkill -9 -f '[r]os-args' 2>/dev/null
  pkill -9 -f '[r]os2 launch' 2>/dev/null
  for _ in $(seq 1 15); do
    pgrep -f '[r]os-args|[r]os2 launch' >/dev/null || break
    pkill -9 -f '[r]os-args|[r]os2 launch' 2>/dev/null; sleep 1
  done
}

cleanup() {
  echo; say "stopping race stack..."
  stop_all
  say "stopped. (simulator window left open)"
  exit 0
}
trap cleanup INT TERM

mkdir -p "$LOGS"
source /opt/ros/jazzy/setup.bash
source $WS/install/setup.bash

if pgrep -f '[r]os-args' >/dev/null; then
  say "old ROS nodes still running -> stopping them first"
  stop_all
fi

# 1) base system (AutoDRIVE bridge + adapter, localization, mux, ...)
say "track: $TRACK   map: $MAP   localization: $LOC"
start_base() {
  # Killed ROS processes leave Fast DDS shared-memory segments in /dev/shm; now and then the next launch
  # then hangs before any node starts (seen twice in a row after a stop). Clean them first.
  fastdds shm clean >/dev/null 2>&1
  ros2 launch stack_master base_system_launch.xml map_name:=$MAP sim:=true sim_type:=autodrive \
    racecar_version:=NUC2 loc_algorithm:=$LOC synpf_shadow:=$SHADOW > "$LOGS/base_system.log" 2>&1 &
  disown
}
say "starting base system  -> log: $LOGS/base_system.log"
start_base
if ! timeout 60 bash -c 'until ss -ltn | grep -q ":4567 "; do sleep 1; done'; then
  say "${c_warn}bridge did not start within 60 s -> restarting the base system once${c_off}"
  stop_all; start_base
  if ! timeout 120 bash -c 'until ss -ltn | grep -q ":4567 "; do sleep 1; done'; then
    echo -e "${c_warn}bridge did not open port 4567 - check $LOGS/base_system.log${c_off}"
    cleanup
  fi
fi
say "AutoDRIVE bridge listening on port 4567"

# 2) simulator (Windows)
WSL_IP=$(hostname -I | awk '{print $1}')
if [ $OPEN_SIM = 1 ]; then
  # which simulator build is open (if any)? practice and compete share the exe name
  RUNNING=$(powershell.exe -NoProfile -Command "(Get-Process 'AutoDRIVE Simulator' -ErrorAction SilentlyContinue).Path" </dev/null 2>/dev/null | tr -d '\r')
  if [ -n "$RUNNING" ] && ! echo "$RUNNING" | grep -qi "iros2026_${TRACK}"; then
    say "the other simulator build is open ($(wslpath -u "$RUNNING" 2>/dev/null || echo "${RUNNING//\\//}")) -> closing it"
    powershell.exe -NoProfile -Command "Stop-Process -Name 'AutoDRIVE Simulator' -Force" </dev/null >/dev/null 2>&1
    sleep 2; RUNNING=""
  fi
  if [ -n "$RUNNING" ]; then
    say "$TRACK simulator already open"
  elif [ -f "$SIM_EXE" ]; then
    say "opening AutoDRIVE $TRACK simulator..."
    # launch via Windows Start-Process so the simulator is NOT a child of this WSL session
    # (otherwise closing/stopping the launcher would also close the simulator)
    WIN_DIR=$(wslpath -w "$(dirname "$SIM_EXE")")
    (cd /mnt/c && timeout 20 powershell.exe -NoProfile -Command \
      "Start-Process -FilePath '$WIN_DIR\\AutoDRIVE Simulator.exe' -WorkingDirectory '$WIN_DIR' " \
      </dev/null >/dev/null 2>&1)
  else
    echo -e "${c_warn}simulator not found at $SIM_EXE${c_off}"
  fi
fi

say "waiting for the simulator to connect..."
# The simulator does not connect on its own after a fresh start (and ignores -ip/-port arguments), so
# sim_connect.ps1 fills IP + port and clicks its "Disconnected" toggle: a real mouse click (Unity ignores
# posted window messages); cursor and focused window are put back afterwards. Only clicked while not
# connected, since clicking the toggle on a live connection disconnects it.
CONNECT_PS1=$(wslpath -w "$(dirname "$(readlink -f "$0")")/sim_connect.ps1" 2>/dev/null)
[ -f "$(dirname "$(readlink -f "$0")")/sim_connect.ps1" ] || CONNECT_PS1=$(wslpath -w "$WS/src/race_stack/state_estimation/tools/race/sim_connect.ps1")
connected() { ss -tn | grep -q 'ESTAB.*:4567 '; }
waited=0
until connected; do
  sleep 1; waited=$((waited+1))
  if [ $AUTOCONNECT = 1 ] && [ $((waited % 10)) = 5 ] && [ $waited -le 65 ] && ! connected; then
    (cd /mnt/c && timeout 30 powershell.exe -NoProfile -ExecutionPolicy Bypass -File "$CONNECT_PS1" \
      -Ip "$WSL_IP" -Port 4567 </dev/null >>"$LOGS/sim_connect.log" 2>&1)
  fi
  if [ $waited = 70 ]; then
    echo -e "${c_warn}"
    echo "  Not connected yet. In the AutoDRIVE window enter   IP: $WSL_IP    Port: 4567   and press Connect"
    echo -e "${c_off}"
  fi
done
say "${c_ok}simulator connected${c_off}"
sleep 3

RVIZ_CFG=${RVIZ_CFG:-$WS/src/race_stack/state_estimation/tools/race/autodrive.rviz}
[ $RVIZ = 1 ] && { say "opening RViz ($RVIZ_CFG)"; rviz2 -d "$RVIZ_CFG" > "$LOGS/rviz.log" 2>&1 & }

# 3) racing controller
if [ $RACE = 1 ]; then
  # The controller sometimes hangs at startup ("service not available, waiting again..."
  # after the state machine's service reply times out) and never publishes /drive.
  # Detect that and restart the time-trials launch (up to 3 attempts).
  for attempt in 1 2 3; do
    say "starting time trials (controller: $CTRL, attempt $attempt) -> log: $LOGS/time_trials.log"
    ros2 launch stack_master time_trials_launch.xml racecar_version:=NUC2 ctrl_algo:=$CTRL \
      > "$LOGS/time_trials.log" 2>&1 &
    disown
    if timeout 40 bash -c 'until timeout 3 ros2 topic echo --once /drive >/dev/null 2>&1; do sleep 1; done'; then
      break
    fi
    echo -e "${c_warn}controller did not start driving (startup hang) - restarting time trials${c_off}"
    pkill -INT -f '[t]ime_trials_launch'; sleep 3
    pkill -9 -f '[t]ime_trials_launch'; pkill -9 -f '__node:=[c]ontroller '; pkill -9 -f '__node:=[s]tate_machine '
    sleep 2
  done
  say "${c_ok}car is racing.${c_off} Live stats below - press Ctrl+C to stop everything."
else
  say "${c_ok}base system ready.${c_off} Drive manually in another terminal:  ros2 run stack_master keyboard_control"
  say "Press Ctrl+C to stop everything."
fi

# 4) live status line, from ONE long-lived node. Do not poll with `ros2 topic echo --once`: every new ROS
#    process is a new DDS participant, and its discovery blocked the AutoDRIVE bridge's publish() for ~330 ms
#    (7-10 stalls per 2 min with the old 4-echoes-per-loop status line, 0 without it).
STATS_PY='
import sys, rclpy
from std_msgs.msg import Int32, Float32
rclpy.init(args=sys.argv); n = rclpy.create_node("race_stats"); v = {}
for k, t, T in (("laps", "lap_count", Int32), ("lapt", "lap_time", Float32), ("best", "best_lap_time", Float32),
                ("col", "collision_count", Int32)):
    n.create_subscription(T, "/autodrive/roboracer_1/" + t, lambda m, k=k: v.__setitem__(k, m.data), 10)
def show():
    f = lambda k, s: s % v[k] if k in v else "-"
    print("\r[race] laps: %-3s  current lap: %6ss  best: %6ss  collisions: %-5s " % (f("laps", "%d"),
          f("lapt", "%.1f"), f("best", "%.1f"), f("col", "%d")), end="", flush=True)
n.create_timer(1.0, show)
try: rclpy.spin(n)
except Exception: pass
'
python3 -c "$STATS_PY" --ros-args -r __node:=race_stats 2>/dev/null &
while true; do
  if ! pgrep -f '[a]utodrive_bridge' >/dev/null; then
    echo; echo -e "${c_warn}base system died - see $LOGS/base_system.log${c_off}"; cleanup
  fi
  sleep 2
done

#!/bin/bash
# Acceptance batch (EVALUATION): the integrated mission N times in a row in headless Gazebo, one row per run, PASS/FAIL.
#   bash ~/sewer_ws/tests/demo_batch.sh 5 demo:=true      # the short demo
#   bash ~/sewer_ws/tests/demo_batch.sh 5                 # the whole network, clean sensors
# Further arguments go to full_mission.launch.py. OUT=<dir> chooses the result folder, MISSION_T=<s> the timeout per run.
source /opt/ros/jazzy/setup.bash
source ~/sewer_ws/install/setup.bash
N=${1:-5}; shift
case " $* " in
  *" demo:=true "*) KIND=demo; T=${MISSION_T:-900} ;;
  *) KIND=full; T=${MISSION_T:-2400} ;;
esac
OUT=${OUT:-$HOME/sewer_ws/logs/batch/${KIND}_$(date +%m%d_%H%M%S)}
if pgrep -f 'grasp_bench\.py' > /dev/null; then echo "a grasp bench is running (grasp_bench.sh stop ends it)"; exit 1; fi
stop_all() {
  local pats=('gz sim' parameter_bridge robot_state_publisher localizer_node collision_counter_node inspection_node
              manipulation_node scan_self_filter_node mission_manager_node route_follower_node blockage_detector_node
              account2_mission_check 'ros2 launch' rviz2 map_server lifecycle_manager static_transform_publisher)
  for p in "${pats[@]}"; do pkill -f -- "$p" 2>/dev/null; done
  sleep 2
  for p in "${pats[@]}"; do pkill -9 -f -- "$p" 2>/dev/null; done
  ros2 daemon stop > /dev/null 2>&1
  sleep 1
}
trap stop_all EXIT
mkdir -p "$OUT"
echo "batch $KIND x $N -> $OUT"
for i in $(seq 1 "$N"); do
  D=$OUT/run$i
  mkdir -p "$D"
  stop_all
  T0=$(date +%s)
  ros2 launch sewer_bringup full_mission.launch.py headless:=true "$@" > "$D/launch.log" 2>&1 &
  python3 ~/sewer_ws/tests/account2_mission_check.py "$T" "$D" > "$D/mission_check.log" 2>&1
  echo $(($(date +%s) - T0)) > "$D/wall_s.txt"
  python3 ~/sewer_ws/tests/batch_summary.py --kind $KIND "$D"
done
echo "== batch $KIND, all runs"
python3 ~/sewer_ws/tests/batch_summary.py --kind $KIND "$OUT"/run* | tee "$OUT/summary.txt"
echo BATCH_DONE

#!/bin/bash
# Grasp bench runner: starts the headless simulator + localization once (kept running between calls, so iterating on
# perception / manipulation Python code costs only the cases), then tests/grasp_bench.py with the given arguments.
#   bash ~/sewer_ws/tests/grasp_bench.sh [grasp_bench.py args]     e.g. --objects S1 --yaws 0,0.3 --out ~/sewer_ws/logs/bench/b1
#   bash ~/sewer_ws/tests/grasp_bench.sh stop                      shut everything down (needed after a URDF change)
source /opt/ros/jazzy/setup.bash
source ~/sewer_ws/install/setup.bash
L=~/sewer_ws/logs/bench
mkdir -p $L
stop_all() {
  local pats=(grasp_bench.py grasp_probe 'ros2 launch' 'ros2 run' 'gz sim' parameter_bridge robot_state_publisher
              localizer_node collision_counter_node inspection_node manipulation_node scan_self_filter_node map_server)
  # another copy of this script still starting up (it would start a second bench that drives the same robot)
  for pid in $(pgrep -f '^(/bin/)?bash [^ ]*grasp_bench\.sh'); do [ "$pid" != "$$" ] && kill -9 "$pid" 2>/dev/null; done
  for p in "${pats[@]}"; do pkill -f -- "$p" 2>/dev/null; done
  sleep 2
  for p in "${pats[@]}"; do pkill -9 -f -- "$p" 2>/dev/null; done
  ros2 daemon stop > /dev/null 2>&1
}
if [ "$1" = "stop" ]; then stop_all; echo stopped; exit 0; fi
if pgrep -f 'grasp_bench\.py' > /dev/null; then echo "a bench is already running (grasp_bench.sh stop ends it)"; exit 1; fi
if ! pgrep -f 'gz sim -r' > /dev/null || ! pgrep -f localizer_node > /dev/null; then
  stop_all
  sleep 1
  setsid ros2 launch sewer_manipulation inspection_sim.launch.py headless:=true ${WORLD:+world:=$WORLD} > $L/sim.log 2>&1 &     # WORLD=/path/file.sdf tests another physics setting (after `grasp_bench.sh stop`)
  sleep 20
  setsid ros2 run sewer_manipulation scan_self_filter_node --ros-args -p use_sim_time:=true > $L/filter.log 2>&1 &
  setsid ros2 launch sewer_bringup localization.launch.py filter:=both network:=sewer_network_v2 \
    scan_source:=/scan_self_filtered > $L/loc.log 2>&1 &
  sleep 14
fi
exec python3 ${BENCH_PY:-$HOME/sewer_ws/tests/grasp_bench.py} "$@"     # BENCH_PY=wrapper.py for A/B runs

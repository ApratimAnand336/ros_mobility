#!/bin/bash
# ros_mobility TEST BED: Unity (the test bed project, in the editor so you can watch) +
# the full ros_mobility stack in lockstep + live graphs + the case console.
# docs/TESTBED.md.
#
#   tools/testbed/run_testbed.sh                 # watch / drive (opens the Unity editor)
#   LINK=rover_now tools/testbed/run_testbed.sh  # another link preset (default: rover)
#   HEADLESS=1 LANE=ramp25 SEQ=slope TAG=x tools/testbed/run_testbed.sh   # one case, no
#        graphics, results in $WORK/x.* (used for the automatic checks)
# (no set -u: ROS setup scripts use unset variables)
HERE=$(cd "$(dirname "$0")" && pwd)
RM=$(cd "$HERE/../.." && pwd)
TB=${TB:-$HOME/mobility_testbed}
UNITY=${UNITY:-/home/apratim/Unity/Hub/Editor/6000.1.17f1/Editor/Unity}
LINK=${LINK:-rover}
WORK=${WORK:-$TB/runs}; mkdir -p "$WORK"
TAG=${TAG:-session_$(date +%H%M%S)}
[ -d "$TB/Assets/TestBed" ] || "$HERE/make_testbed.sh" || exit 1

ulimit -n 4096
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-79}
source /opt/ros/jazzy/setup.bash
source /home/apratim/ROS_unity/ros_ws/install/setup.bash
source "$RM/install/setup.bash"
if ss -ltn 2>/dev/null | grep -q ":10000 "; then
  echo "port 10000 is in use (another Unity/ros_mobility session?); stop it first"; exit 1
fi
CFG=$(ros2 pkg prefix mobility_bringup)/share/mobility_bringup/config
PARAMS="$WORK/$TAG.params.yaml"
cp "$HERE/testbed.yaml" "$PARAMS"
if [ -n "$SEQ" ]; then printf 'scripted_drive:\n  ros__parameters:\n    sequence: %s\n' "$SEQ" >> "$PARAMS"; fi
export TESTBED_PARAMS="$CFG/geometry.yaml:$CFG/common.yaml:$CFG/autotune.yaml:$CFG/unity.yaml:$CFG/unity_effort.yaml:$CFG/link_$LINK.yaml:$PARAMS"

PIDS=()
cleanup() {
  for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done
  sleep 2
  for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done
}
trap cleanup EXIT

"$(ros2 pkg prefix mobility_hw)/lib/mobility_hw/unity_endpoint" \
  --ros-args -p ROS_IP:=127.0.0.1 > "$WORK/$TAG.endpoint.log" 2>&1 &
PIDS+=($!)
ULOG="$WORK/$TAG.unity.log"; rm -f "$ULOG"
if [ -n "$HEADLESS" ]; then
  "$UNITY" -batchmode -nographics -disable-assembly-updater -projectPath "$TB" \
    -executeMethod TestBedBoot.Run -logFile "$ULOG" -runSeconds "${RUN:-200}" \
    -traceOut "$WORK/$TAG.csv" -lane "${LANE:-flat}" ${UNITY_ARGS} > /dev/null 2>&1 &
else
  "$UNITY" -projectPath "$TB" -executeMethod TestBedBoot.Run -logFile "$ULOG" \
    -lane "${LANE:-flat}" ${UNITY_ARGS} > /dev/null 2>&1 &
fi
UP=$!; PIDS+=($UP)
echo "starting Unity (the first start imports the project: several minutes)..."
for i in $(seq 1 1200); do
  grep -q "\[MobilityBridge\] ready" "$ULOG" 2>/dev/null && break
  kill -0 $UP 2>/dev/null || { echo "Unity exited early:"; grep -E "error|Error" "$ULOG" | head -20; exit 1; }
  sleep 1
done
grep -q "\[MobilityBridge\] ready" "$ULOG" || { echo "the bridge never came up ($ULOG)"; exit 1; }
echo "Unity up after ${i}s"
LARGS="domain:=unity start_endpoint:=false unity_control:=effort lockstep:=true link:=$LINK publish_odom:=true extra_params:=$PARAMS"
if [ -n "$HEADLESS" ]; then
  python3 "$HERE/record_case.py" --out "$WORK/$TAG.jsonl" > "$WORK/$TAG.summary.txt" 2>&1 &
  REC=$!; PIDS+=($REC)
  timeout -s INT -k 20 ${ROSTIME:-240} ros2 launch mobility_bringup mobility.launch.py $LARGS demo:=true \
    > "$WORK/$TAG.ros.log" 2>&1
  kill -INT $REC; wait $REC
  sed -n '/segment/,/RESULT/p' "$WORK/$TAG.ros.log" | sed 's/^\[scripted_drive-[0-9]*\] //'
  cat "$WORK/$TAG.summary.txt"
  exit 0
fi
ros2 launch mobility_bringup mobility.launch.py $LARGS > "$WORK/$TAG.ros.log" 2>&1 &
PIDS+=($!)
python3 "$HERE/testbed_monitor.py" > "$WORK/$TAG.monitor.log" 2>&1 &
PIDS+=($!)
python3 "$HERE/record_case.py" --out "$WORK/$TAG.jsonl" > "$WORK/$TAG.summary.txt" 2>&1 &
PIDS+=($!)
echo "stack up. Logs: $WORK/$TAG.*   (Unity: $ULOG)"
python3 "$HERE/testbed_console.py"

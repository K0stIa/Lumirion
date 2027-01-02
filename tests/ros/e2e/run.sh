#!/bin/bash
# End-to-end run without hardware: the real firmware on a simulated motor behind
# a pseudo-terminal, the real scanner launch file (Velodyne driver, encoder_node,
# deskew node) and a synthetic VLP-16 sending UDP packets. Scenarios: parked
# head, scan, jammed motor, hung host, dead host.
#
# Needs a ROS 2 Jazzy image with the launch file's packages and g++, and the
# SimpleFOC sources that `pio test -e native` fetches into firmware/vlp16-head/.pio.
#
#     podman run --rm -v "$PWD":/ws:ro <ros-jazzy image> bash /ws/tests/ros/e2e/run.sh [teensy40|teensy40_belt5]
#
# FW_SRC and ROS_SRC point at another checkout's firmware/vlp16-head/src and
# ros2_ws/src to run the same scenarios on an older version.
variant=${1:-teensy40}
repo=$(cd "$(dirname "$0")/../../.." && pwd)
here=$repo/tests/ros/e2e
fw=$repo/firmware/vlp16-head
fw_src=${FW_SRC:-$fw/src}
ros_src=${ROS_SRC:-$repo/ros2_ws/src}
foc="$fw/.pio/libdeps/native/Simple FOC/src"
[ -d "$foc" ] || { echo "SimpleFOC sources missing: run 'pio test -e native' in $fw first"; exit 2; }
case $variant in
  teensy40) flags="-DHEAD_POLE_PAIRS=11 -DHEAD_GEAR_RATIO=1.0 -DHEAD_OPEN_LOOP=0 -DHEAD_SUPPLY_V=12.0f -DHEAD_VOLTAGE_LIMIT=8.0f -DHEAD_PHASE_RESISTANCE=7.2f" ;;
  teensy40_belt5) flags="-DHEAD_POLE_PAIRS=7 -DHEAD_GEAR_RATIO=5.0 -DHEAD_OPEN_LOOP=1 -DHEAD_SUPPLY_V=11.1f -DHEAD_VOLTAGE_LIMIT=9.0f" ;;
  *) echo "unknown variant $variant"; exit 2 ;;
esac

source /opt/ros/jazzy/setup.bash
work=$(mktemp -d) && cd "$work"
g++ -O2 -w -std=gnu++17 -DSIMPLEFOC_DISABLE_DEBUG $flags -I"$fw_src" -I"$(dirname "$fw_src")/lib/head_logic" \
    -I"$fw/test/sim" -I"$foc" "$here/head_sim.cpp" -o head_sim || exit 2
colcon build --base-paths "$ros_src" --packages-select encoder_bridge lumirion_vlp16 \
    > colcon.log 2>&1 || { tail -20 colcon.log; exit 2; }
source install/setup.bash
rig=$(ros2 pkg prefix lumirion_vlp16)/share/lumirion_vlp16/config/rig_vlp16.yaml

./head_sim --link /tmp/ttyTeensy > head.log 2>&1 &
sim_pid=$!
sleep 1
ros2 launch lumirion_vlp16 vlp16_scanner.launch.py serial_port:=/tmp/ttyTeensy \
    device_ip:=127.0.0.1 mono:=false thermal:=false > launch.log 2>&1 &
PYTHONPATH=$PYTHONPATH python3 "$here/synthetic_lidar.py" "$rig" > lidar.log 2>&1 &
python3 "$here/sweep_monitor.py" > sweeps.log 2>&1 &
trap 'kill $(jobs -p) 2>/dev/null; pkill -P $$ 2>/dev/null' EXIT

fail=0
check() {  # check "<what>" <command...>
  local what=$1; shift
  if "$@"; then echo "  ok    $what"; else echo "  FAIL  $what"; fail=1; fi
}
cmd() { ros2 topic pub --once /motor_cmd std_msgs/String "{data: '$1'}" > /dev/null 2>&1; }
state() { grep STATE head.log | tail -1; }
powered() { state | grep -q "powered=$1"; }
head_deg() { state | sed 's/.*head_deg=\([-0-9.]*\).*/\1/'; }
turned_more_than() {  # degrees within the next $2 seconds
  local a=$(head_deg); sleep "$2"; local b=$(head_deg)
  python3 -c "import sys; sys.exit(0 if abs($b - $a) > $1 else 1)"
}
pid_of() { pgrep -f "$1" | head -1; }
rss_mb() { echo $(( $(ps -o rss= -p "$1") / 1024 )); }
sweeps() { grep -c SWEEP sweeps.log; }

sleep 8
echo "variant $variant, firmware $fw_src"
echo "1. Parked head, lidar streaming for 45 s"
deskew_pid=$(pid_of "lumirion_vlp16/deskew_node")
m0=$(rss_mb "$deskew_pid"); sleep 45; m1=$(rss_mb "$deskew_pid")
clouds_out=$(grep "vlp16_deskew.*clouds in" launch.log | tail -1 | sed 's/.* out \([0-9]*\).*/\1/')
check "lidar clouds pass through the deskew node (${clouds_out:-0} so far)" test "${clouds_out:-0}" -gt 100
echo "        deskew node memory: $m0 MB -> $m1 MB"
check "deskew node memory grew by less than 100 MB" test $((m1 - m0)) -lt 100
check "no sweep was published" test "$(sweeps)" -eq 0

echo "2. Scan at 10 rpm for 20 s"
cmd v10; sleep 3
check "head is powered" powered 1
check "head turns" turned_more_than 100 3
sleep 14
check "at least two sweeps were published" test "$(sweeps)" -ge 2
echo "        $(tail -1 sweeps.log)"

echo "3. Motor jammed while scanning"
kill -USR1 $sim_pid; sleep 8
check "firmware reported STALL" grep -q "# STALL" head.log
check "motor is off" powered 0
cmd v10; sleep 2
check "motion command is refused while the stall is latched" powered 0
kill -USR2 $sim_pid; cmd x; cmd v10; sleep 3
check "after x the freed head scans again" turned_more_than 50 2

echo "4. Host hangs (encoder_node frozen with SIGSTOP)"
enc_pid=$(pid_of "encoder_bridge/encoder_node")
kill -STOP "$enc_pid"; sleep 6
check "firmware reported LINK" grep -q "# LINK no command" head.log
check "motor is off" powered 0
kill -CONT "$enc_pid"; sleep 2
check "head stays stopped after the host comes back" powered 0

echo "5. Host dies (encoder_node killed with SIGKILL, launch respawns it after 5 s)"
cmd v10; sleep 3
check "head scans again" turned_more_than 50 2
kill -9 "$(pid_of "encoder_bridge/encoder_node")"; sleep 4.5
check "motor is off before the respawn" powered 0

[ $fail -eq 0 ] && echo PASS || echo FAIL
if [ -n "$KEEP_LOGS" ]; then cp head.log launch.log lidar.log sweeps.log "$KEEP_LOGS"/ 2>/dev/null; fi
exit $fail

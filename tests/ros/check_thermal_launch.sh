#!/bin/bash
# Checks what vlp16_scanner.launch.py hands to the thermal camera driver:
# image_size must be the integer pair [width, height] and the image must be
# published where the rig file and the recorder expect it.
#
# Needs ROS 2 Jazzy with v4l2_camera, velodyne_pointcloud and colcon; no camera
# or lidar is required. Run from anywhere:
#     bash tests/ros/check_thermal_launch.sh
# In a container:
#     podman run --rm -v "$PWD":/ws:ro <ros-jazzy image> bash /ws/tests/ros/check_thermal_launch.sh
repo=$(cd "$(dirname "$0")/../.." && pwd)
source /opt/ros/jazzy/setup.bash
work=$(mktemp -d)
cd "$work"
colcon build --base-paths "$repo/ros2_ws/src" --packages-select encoder_bridge lumirion_vlp16 \
    >colcon.log 2>&1 || { tail -20 colcon.log; exit 1; }
source install/setup.bash
ros2 launch lumirion_vlp16 vlp16_scanner.launch.py mono:=false deskew:=false record:=false \
    >launch.log 2>&1 &
launch_pid=$!
trap 'kill $launch_pid 2>/dev/null' EXIT
sleep 10

params=$(pgrep -f v4l2_camera_node | head -1 | xargs -I{} sh -c "tr '\0' '\n' </proc/{}/cmdline" \
         | grep launch_params | head -1)
size=$(python3 -c "
import sys, yaml
doc = yaml.safe_load(open(sys.argv[1]))
print(next(iter(doc.values()))['ros__parameters']['image_size'])" "$params")
topics=$(ros2 topic list | grep -E 'image_raw|camera_info' | sort | tr '\n' ' ')
echo "image_size: $size"
echo "topics:     $topics"

fail=0
[ "$size" = "[720, 576]" ] || { echo "FAIL image_size is not [720, 576]"; fail=1; }
case " $topics" in *" /thermal/image_raw "*) ;; *) echo "FAIL /thermal/image_raw is not published"; fail=1 ;; esac
[ $fail = 0 ] && echo "PASS"
exit $fail

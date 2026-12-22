#!/usr/bin/env bash
# Build and test kokalos as a ROS 2 Jazzy package, then launch the mock robot
# for a few seconds and check that /joint_states carries all 43 actuators.
# Runs inside ros:jazzy-ros-base (CI) with the repo at /ws/src/kokalos:
#   docker run --rm -v "$PWD":/ws/src/kokalos:ro ros:jazzy-ros-base /ws/src/kokalos/tools/ci_colcon.sh
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers ros-jazzy-robot-state-publisher \
  ros-jazzy-ament-cmake-gtest git
set +u; source /opt/ros/jazzy/setup.bash; set -u
cd /ws
export MAKEFLAGS=-j2
colcon build --parallel-workers 1 --packages-select kokalos --event-handlers console_direct+ --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
colcon test --packages-select kokalos --event-handlers console_direct+
colcon test-result --verbose

set +u; source install/setup.bash; set -u
ros2 launch kokalos mock_bringup.launch.py > /tmp/launch.log 2>&1 &
LAUNCH=$!
ok=0
for _ in $(seq 1 30); do
  sleep 1
  if timeout 5 ros2 topic echo --once /joint_states sensor_msgs/msg/JointState > /tmp/js.txt 2>/dev/null; then ok=1; break; fi
done
kill -INT $LAUNCH || true; sleep 2; kill -9 $LAUNCH 2>/dev/null || true
cat /tmp/launch.log | grep -E "kokalos|ERROR|error|Configured|activated|Loaded" | head -40
if [ "$ok" != 1 ]; then echo "FAIL: no /joint_states from the mock robot"; exit 1; fi
n=$(python3 -c "import re,sys; t=open('/tmp/js.txt').read(); s=t.split('name:')[1].split('position:')[0]; print(len(re.findall(r'^- ', s, re.M)))")
echo "joint_states names: $n"
grep -A3 "^- knee_left" /tmp/js.txt >/dev/null || true
[ "$n" = 43 ] || { echo "FAIL: expected 43 joints"; exit 1; }
echo "MOCK LAUNCH OK"

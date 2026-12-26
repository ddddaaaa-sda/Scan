#!/usr/bin/env bash
set -euo pipefail

# Must match start_*_stack.sh DDS settings, otherwise the zero-velocity
# / trigger messages below go to domain 0 and never reach the robot.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-1}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

set +u
source /opt/ros/humble/setup.bash
source "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)/install/setup.bash"
set -u

case "${1:-start}" in
  start|true)
    ros2 topic pub --once /trigger_plan std_msgs/msg/Bool "{data: true}"
    ;;
  stop|false)
    ros2 topic pub --once /trigger_plan std_msgs/msg/Bool "{data: false}"
    ;;
  *)
    echo "Usage: $0 {start|stop}"
    exit 2
    ;;
esac

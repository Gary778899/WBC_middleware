#!/usr/bin/env bash
set -euo pipefail

# Host-side ROS 2 visibility test for robot <-> host discovery.
# Starts one publisher and one service with unique names so robot can probe them.

set +u
source /opt/ros/humble/setup.bash
source "$(cd "$(dirname "$0")/.." && pwd)/install/setup.bash"
set -u

ROS2_SAFE="$(cd "$(dirname "$0")" && pwd)/ros2_safe.sh"

unset RMW_IMPLEMENTATION
unset CYCLONEDDS_URI

export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

for pkg in demo_nodes_cpp examples_rclcpp_minimal_service example_interfaces; do
  if ! ros2 pkg prefix "${pkg}" >/dev/null 2>&1; then
    echo "[host] ERROR: missing ROS package: ${pkg}" >&2
    echo "[host] Install it with: sudo apt install ros-humble-${pkg//_/-}" >&2
    exit 1
  fi
done

TOPIC_NAME="/chatter"
SERVICE_NAME="/add_two_ints"

echo "[host] ENV: RMW=${RMW_IMPLEMENTATION-} DOMAIN=${ROS_DOMAIN_ID} LOCALHOST=${ROS_LOCALHOST_ONLY}"
echo "[host] Starting publisher: ${TOPIC_NAME}"
echo "[host] Starting service: ${SERVICE_NAME}"

ros2 run demo_nodes_cpp talker > /tmp/host_probe_talker.log 2>&1 &
TALKER_PID=$!

ros2 run examples_rclcpp_minimal_service service_main > /tmp/host_probe_service.log 2>&1 &
SERVICE_PID=$!

cleanup() {
  kill "${TALKER_PID}" "${SERVICE_PID}" >/dev/null 2>&1 || true
}
trap cleanup EXIT INT TERM

sleep 3

echo "[host] Local sanity check (service call should return sum=7):"
timeout 8 ros2 service call "${SERVICE_NAME}" example_interfaces/srv/AddTwoInts '{a: 2, b: 5}' || true

echo ""
echo "[host] KEEP THIS TERMINAL RUNNING."
echo "[robot] In another terminal on robot, run:"
echo "  source /opt/ros/humble/setup.bash"
echo "  export ROS_LOCALHOST_ONLY=0"
echo "  export ROS_DOMAIN_ID=${ROS_DOMAIN_ID}"
echo "  ${ROS2_SAFE} topic list | grep ${TOPIC_NAME}"
echo "  ${ROS2_SAFE} service call ${SERVICE_NAME} example_interfaces/srv/AddTwoInts \"{a: 2, b: 5}\""
echo ""
echo "[host] Logs: /tmp/host_probe_talker.log and /tmp/host_probe_service.log"

while true; do
  sleep 2
done

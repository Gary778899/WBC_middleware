#!/usr/bin/env bash
set -eu
# Some environments/shell wrappers on robot images may not support pipefail.
(set -o pipefail) >/dev/null 2>&1 && set -o pipefail

# Robot-side check script for host probe endpoints.

ROS2_SAFE="$(cd "$(dirname "$0")" && pwd)/ros2_safe.sh"

detect_ros_setup() {
	if [[ -n "${ROS_DISTRO:-}" && -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
		echo "/opt/ros/${ROS_DISTRO}/setup.bash"
		return 0
	fi

	if [[ -f "/opt/ros/humble/setup.bash" ]]; then
		echo "/opt/ros/humble/setup.bash"
		return 0
	fi

	local first_setup
	first_setup="$(ls /opt/ros/*/setup.bash 2>/dev/null | head -n 1 || true)"
	if [[ -n "${first_setup}" ]]; then
		echo "${first_setup}"
		return 0
	fi

	return 1
}

ROS_SETUP="$(detect_ros_setup || true)"
if [[ -z "${ROS_SETUP}" ]]; then
	echo "[robot] ERROR: No ROS setup.bash found under /opt/ros" >&2
	exit 1
fi

set +u
source "${ROS_SETUP}"
set -u

export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"

TOPIC_NAME="${1:-/chatter}"
SERVICE_NAME="${2:-/add_two_ints}"

if [[ "${TOPIC_NAME}" == "doctor" ]]; then
	shift || true
	TOPIC_HINT="${1:-}"
	SERVICE_HINT="${2:-}"

	echo "[robot] ROS setup: ${ROS_SETUP}"
	echo "[robot] ENV: RMW=${RMW_IMPLEMENTATION-} DOMAIN=${ROS_DOMAIN_ID} LOCALHOST=${ROS_LOCALHOST_ONLY}"

	echo "[robot] Discovery snapshot:"
	"${ROS2_SAFE}" topic list || true
	"${ROS2_SAFE}" service list || true
	"${ROS2_SAFE}" node list || true

	if [[ -n "${TOPIC_HINT}" ]]; then
		echo "[robot] Topic hint: ${TOPIC_HINT}"
		"${ROS2_SAFE}" topic list | grep -F -- "${TOPIC_HINT}" || true
	fi

	if [[ -n "${SERVICE_HINT}" ]]; then
		echo "[robot] Service hint: ${SERVICE_HINT}"
		"${ROS2_SAFE}" service list | grep -F -- "${SERVICE_HINT}" || true
	fi

	exit 0
fi

echo "[robot] ROS setup: ${ROS_SETUP}"
echo "[robot] ENV: RMW=${RMW_IMPLEMENTATION-} DOMAIN=${ROS_DOMAIN_ID} LOCALHOST=${ROS_LOCALHOST_ONLY}"

echo "[robot] Searching topic: ${TOPIC_NAME}"
"${ROS2_SAFE}" topic list | grep "${TOPIC_NAME}" || true
"${ROS2_SAFE}" topic echo "${TOPIC_NAME}" --once || true

echo "[robot] Searching service: ${SERVICE_NAME}"
"${ROS2_SAFE}" service list | grep "${SERVICE_NAME}" || true

echo "[robot] Calling service (success means robot can reach host)..."
"${ROS2_SAFE}" service call "${SERVICE_NAME}" example_interfaces/srv/AddTwoInts "{a: 2, b: 5}" || true

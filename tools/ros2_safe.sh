#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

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
	echo "[ros2-safe] ERROR: No ROS setup.bash found under /opt/ros" >&2
	exit 1
fi

set +u
source "${ROS_SETUP}"
if [[ -f "${REPO_ROOT}/install/setup.bash" ]]; then
	source "${REPO_ROOT}/install/setup.bash"
fi
set -u

ROS2SAFE_TIMEOUT="${ROS2SAFE_TIMEOUT:-8}"
ROS2SAFE_NO_DAEMON="${ROS2SAFE_NO_DAEMON:-1}"

run_ros2() {
	timeout "${ROS2SAFE_TIMEOUT}" ros2 "$@"
}

inject_no_daemon() {
	if [[ "${ROS2SAFE_NO_DAEMON}" == "1" ]]; then
		"$@" --no-daemon
	else
		"$@"
	fi
}

print_diagnostics() {
	echo "[ros2-safe] ROS setup: ${ROS_SETUP}"
	echo "[ros2-safe] ROS_DISTRO=${ROS_DISTRO-}"
	echo "[ros2-safe] ROS_DOMAIN_ID=${ROS_DOMAIN_ID-}"
	echo "[ros2-safe] ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY-}"
	echo "[ros2-safe] RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION-}"
	echo "[ros2-safe] CYCLONEDDS_URI=${CYCLONEDDS_URI-}"
	echo "[ros2-safe] ROS2SAFE_NO_DAEMON=${ROS2SAFE_NO_DAEMON}"
	echo "[ros2-safe] ROS2SAFE_TIMEOUT=${ROS2SAFE_TIMEOUT}"

	if [[ "${ROS_LOCALHOST_ONLY:-0}" != "0" ]]; then
		echo "[ros2-safe] WARNING: ROS_LOCALHOST_ONLY is not 0, so DDS discovery will stay on localhost."
	fi

	if [[ -z "${ROS_DOMAIN_ID:-}" ]]; then
		echo "[ros2-safe] WARNING: ROS_DOMAIN_ID is unset; host and robot must still match on the same domain."
	fi

	if [[ -n "${CYCLONEDDS_URI:-}" ]]; then
		echo "[ros2-safe] NOTE: CYCLONEDDS_URI is set and may override default discovery behavior."
	fi
}

if [[ "${1:-}" == "doctor" ]]; then
	shift || true
	print_diagnostics

	TOPIC_HINT="${1:-}"
	SERVICE_HINT="${2:-}"

	# If only one hint is provided and it looks like a service path, use it for service matching.
	if [[ -z "${SERVICE_HINT}" && "${TOPIC_HINT}" == *"/srv/"* ]]; then
		SERVICE_HINT="${TOPIC_HINT}"
	fi

	echo "[ros2-safe] Discovery snapshot:"
	inject_no_daemon run_ros2 topic list || true
	inject_no_daemon run_ros2 service list || true
	inject_no_daemon run_ros2 node list || true

	if [[ -n "${TOPIC_HINT}" ]]; then
		echo "[ros2-safe] Topic hint: ${TOPIC_HINT}"
		inject_no_daemon run_ros2 topic list | grep -F -- "${TOPIC_HINT}" || true
	fi

	if [[ -n "${SERVICE_HINT}" ]]; then
		echo "[ros2-safe] Service hint: ${SERVICE_HINT}"
		inject_no_daemon run_ros2 service list | grep -F -- "${SERVICE_HINT}" || true
	fi

	exit 0
fi

if [[ $# -lt 2 ]]; then
	echo "Usage: $0 <topic|service|node> <list|echo|info|call> [args...]" >&2
	echo "       $0 doctor [topic_hint] [service_hint]" >&2
	exit 2
fi

COMMAND_GROUP="$1"
COMMAND_VERB="$2"
shift 2

case "${COMMAND_GROUP}:${COMMAND_VERB}" in
	topic:list)
		inject_no_daemon run_ros2 topic list "$@"
		;;
	topic:echo)
		inject_no_daemon run_ros2 topic echo "$@"
		;;
	topic:info)
		inject_no_daemon run_ros2 topic info "$@"
		;;
	service:list)
		inject_no_daemon run_ros2 service list "$@"
		;;
	node:list)
		inject_no_daemon run_ros2 node list "$@"
		;;
	*)
		run_ros2 "${COMMAND_GROUP}" "${COMMAND_VERB}" "$@"
		;;
esac
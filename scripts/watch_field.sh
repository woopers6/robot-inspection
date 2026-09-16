#!/usr/bin/env bash
# Watch a running field pipeline from a second terminal.
#
# The pipeline is normally started over SSH by the Windows bridge app, so
# its output goes back to that app and nothing appears on the Jetson's own
# screen. This script gives that screen something to show.
#
#   ./scripts/watch_field.sh            # tail the current launch log
#   ./scripts/watch_field.sh topics     # list topics
#   ./scripts/watch_field.sh hz         # depth cloud rate
#   ./scripts/watch_field.sh map        # occupancy grid header
#   ./scripts/watch_field.sh goal       # the next goal, as published
#   ./scripts/watch_field.sh rviz       # the viewer, on this screen
#
# It does NOT start the pipeline. Two launches at once fight over Spot.
set -euo pipefail

WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# The pipeline runs on the domain the config names, and a shell that has
# not been told about it lands on domain 0 and sees an empty graph - the
# topics look absent when they are simply somewhere else. Read the domain
# out of the file rather than sourcing it, which would also drag Spot's
# credentials into an interactive shell.
# shellcheck source=scripts/field_config.sh
source "${WORKSPACE_ROOT}/scripts/field_config.sh"
domain="$(field_config_value ROS_DOMAIN_ID)"
if [[ "${domain}" =~ ^[0-9]+$ ]]; then
  export ROS_DOMAIN_ID="${domain}"
fi

set +u
source /opt/ros/jazzy/setup.bash
if [[ -f "${WORKSPACE_ROOT}/install/setup.bash" ]]; then
  source "${WORKSPACE_ROOT}/install/setup.bash"
fi
set -u

echo "watching ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"

case "${1:-log}" in
  log)
    log_dir="$(ls -dt "${WORKSPACE_ROOT}"/log/field/*/ 2>/dev/null | head -1 || true)"
    if [[ -z "${log_dir}" ]]; then
      echo "No launch logs under ${WORKSPACE_ROOT}/log/field yet."
      echo "Press Start Mission first, then run this again."
      exit 1
    fi
    echo "tailing ${log_dir}launch.log"
    exec tail -F "${log_dir}launch.log"
    ;;
  topics)  exec ros2 topic list ;;
  hz)      exec ros2 topic hz /depth/points ;;
  map)     exec ros2 topic echo /mapping/occupancy --field info ;;
  goal)    exec ros2 topic echo /infrastructure/inspection_goal ;;
  rviz)    exec rviz2 -d "${WORKSPACE_ROOT}/install/defect_detection/share/defect_detection/config/defect_visualization.rviz" ;;
  *)
    echo "Unknown option '${1}'. Use: log | topics | hz | map | goal | rviz"
    exit 1
    ;;
esac

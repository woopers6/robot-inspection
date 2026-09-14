#!/usr/bin/env bash
# Send a command to a running field mission.
#
#   ./scripts/mission_command.sh return_home     walk home and end the mission
#
# The Windows console calls this over SSH when the operator presses Finish
# Mission. It deliberately does not depend on the Jetson being able to reach
# the console: SSH from Windows to the Jetson is the one link that is known
# to work whenever Start and Stop do, while the console's HTTP port is at the
# mercy of Windows Firewall and whatever address DHCP handed out.
set -euo pipefail

WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
FIELD_CONFIG="${FIELD_CONFIG:-${WORKSPACE_ROOT}/config/field.env}"

# The mission runs on the domain field.env names. A shell that has not been
# told lands on domain 0 and publishes into an empty graph: the command
# "succeeds" and nothing happens. Read only the domain, so Spot's
# credentials are not pulled into this environment.
if [[ -f "${FIELD_CONFIG}" ]]; then
  domain="$(sed -nE 's/^[[:space:]]*(export[[:space:]]+)?ROS_DOMAIN_ID=([0-9]+).*/\2/p' \
              "${FIELD_CONFIG}" | tail -1)"
  if [[ -n "${domain}" ]]; then
    export ROS_DOMAIN_ID="${domain}"
  fi
fi

set +u
source /opt/ros/jazzy/setup.bash
set -u

case "${1:-}" in
  return_home)
    topic="${MISSION_RETURN_HOME_TOPIC:-/mission/return_home}"
    if ! pgrep -f 'mission_manager' >/dev/null; then
      echo "No mission_manager is running on this Jetson; nothing to send home."
      exit 1
    fi
    echo "Asking the mission to return home (ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0})"
    # Several copies over a couple of seconds, because a one-shot publisher
    # can exit before discovery has matched it to the mission manager. The
    # manager acts on the first one and ignores the rest.
    ros2 topic pub --times 5 --rate 2 "${topic}" std_msgs/msg/Bool '{data: true}' \
      >/dev/null
    echo "Return home requested."
    ;;
  *)
    echo "Usage: $0 return_home"
    exit 2
    ;;
esac

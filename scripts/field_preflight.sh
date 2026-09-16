#!/usr/bin/env bash
set -euo pipefail

# Everything the mission needs is behind one link to Spot: the depth images
# that build the map, the vision-frame pose that localizes it, and the motion
# commands. Check that before the robot is standing in a field.

MODE="${1:-mission}"
WORKSPACE_ROOT="$(
  cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd
)"
# run_field.sh has already loaded the config and applied the console's
# command-line values. Loading it again here would put the file's values back
# over them, and preflight would check a console URL nothing is using.
if [[ -z "${FIELD_CONFIG_LOADED:-}" ]]; then
  # shellcheck source=scripts/field_config.sh
  source "${WORKSPACE_ROOT}/scripts/field_config.sh"
  load_field_config >/dev/null || true
fi

failures=0

# Which code is about to run, and whether the pull-on-startup actually pulled.
"${WORKSPACE_ROOT}/scripts/code_version.sh" || true

fail() {
  printf 'FAIL: %s\n' "$1"
  failures=$((failures + 1))
}

if python3 -c 'import rclpy' >/dev/null 2>&1; then
  printf 'OK:   ROS Python (rclpy) import\n'
else
  fail 'rclpy is unavailable; source /opt/ros/jazzy/setup.bash'
fi

if python3 -c 'import bosdyn.client' >/dev/null 2>&1; then
  printf 'OK:   Boston Dynamics SDK (bosdyn-client) import\n'
else
  fail 'bosdyn-client is unavailable; install requirements-field.txt'
fi

if [[ -z "${SPOT_IP:-}" ]]; then
  fail "SPOT_IP is not set (config/site.env)"
elif command -v ping >/dev/null 2>&1; then
  if ping -c 1 -W 2 "${SPOT_IP}" >/dev/null 2>&1; then
    printf 'OK:   Spot is reachable at %s\n' "${SPOT_IP}"
  else
    fail "Spot did not answer at ${SPOT_IP}"
  fi
fi

# Either a login or payload credentials will do, but one of them is needed.
if [[ -n "${SPOT_USERNAME:-}" && -n "${SPOT_PASSWORD:-}" ]]; then
  printf 'OK:   Spot user credentials are set\n'
elif [[ -n "${SPOT_PAYLOAD_GUID:-}" && -n "${SPOT_PAYLOAD_SECRET:-}" ]]; then
  printf 'OK:   Spot payload credentials are set\n'
  printf '      (the payload must also be authorized in Spot admin, or\n'
  printf '       these fail silently)\n'
else
  fail 'no Spot credentials: put SPOT_USERNAME and SPOT_PASSWORD in config/credentials.env (see config/credentials.env.example)'
fi

# The old TRIMBLE_* names still work; run_field.sh maps them before this
# runs, but preflight is also run directly, so accept both here.
console_bridge="${OPERATOR_CONSOLE_BRIDGE:-${TRIMBLE_WINDOWS_BRIDGE:-false}}"
console_url="${OPERATOR_CONSOLE_URL:-${TRIMBLE_WINDOWS_URL:-}}"
if [[ "${console_bridge}" == "true" ]]; then
  if [[ -z "${console_url}" ]]; then
    fail 'OPERATOR_CONSOLE_BRIDGE is on but OPERATOR_CONSOLE_URL is not set'
  elif command -v curl >/dev/null 2>&1 \
      && curl -fsS --max-time 3 "${console_url}/status" >/dev/null 2>&1; then
    printf 'OK:   robot console answered at %s\n' "${console_url}"
  else
    printf 'WARN: no answer from the robot console at %s\n' "${console_url}"
    printf '      (start the console app on the laptop; the robot still maps\n'
    printf '       and walks without it, it just cannot request a scan)\n'
  fi
fi

if [[ "${MODE}" == "test" ]]; then
  printf 'OK:   test mode: no lease is taken, so Spot cannot be commanded\n'
  printf '      to move. Motion goals go to %s\n' \
    "${ROBOT_GOAL_JOURNAL_PATH:-/tmp/mission_motion_journal.jsonl}"
  printf '      The robot still needs room around it: the cameras only see\n'
  printf '      what is in front of them, so park it where the map is worth\n'
  printf '      building.\n'
elif [[ "${ROBOT_GOAL_BRIDGE:-false}" == "true" ]]; then
  printf 'WARN: motion is ENABLED (ROBOT_GOAL_BRIDGE=true). Keep the e-stop\n'
  printf '      in hand and a spotter on the robot.\n'
else
  # Say this out loud. Without it the only symptom is a robot that maps
  # and plans perfectly and never takes a step, and the only evidence is
  # a node quietly missing from the launch list.
  printf 'NOTE: motion is DISABLED (ROBOT_GOAL_BRIDGE=%s). The robot will map\n' \
    "${ROBOT_GOAL_BRIDGE:-false}"
  printf '      and publish goals but never walk - no goal bridge is started.\n'
  printf '      Set ROBOT_GOAL_BRIDGE=true in %s to drive.\n' \
    "${FIELD_CONFIG:-config/site.env}"
fi

if ((failures > 0)); then
  printf '\nPreflight failed with %d problem(s).\n' "${failures}"
  exit 1
fi

printf '\nPreflight passed for %s mode.\n' "${MODE}"

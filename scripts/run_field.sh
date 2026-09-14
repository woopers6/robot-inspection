#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: $0 [mission|test|bench]"
  echo
  echo "  mission   The field pipeline: Spot's own five stereo depth cameras"
  echo "            build the map, the planner explores frontiers to map a"
  echo "            bounded radius, the scan planner picks the best vantages"
  echo "            and triggers the scanner there, and the robot walks"
  echo "            back to its start pose before waiting for the E57."
  echo "  test      The whole mission with the legs left out. Spot is"
  echo "            connected for real and its cameras build a real map, but"
  echo "            every motion command is written to a journal instead of"
  echo "            being sent. No lease is taken, so the robot cannot move."
  echo "  bench     Reduced bringup: no map, no planners, no mission. For"
  echo "            checking the robot link and the operator console."
  echo
  echo "Motion stays off until ROBOT_GOAL_BRIDGE=true in config/field.env,"
  echo "and test mode keeps it off whatever config/field.env says."
  exit 2
}

MODE="mission"
while [[ $# -gt 0 ]]; do
  case "$1" in
    mission|test|bench) MODE="$1"; shift ;;
    # Older names for the recorded rehearsal.
    dry|dryrun|dry-run|rehearse) MODE="test"; shift ;;
    # Older names for the one field pipeline.
    coverage|onboard|full|transport) MODE="mission"; shift ;;
    -h|--help) usage ;;
    *) echo "Unknown argument: $1"; usage ;;
  esac
done

WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export WORKSPACE_ROOT
export FIELD_CONFIG="${FIELD_CONFIG:-${WORKSPACE_ROOT}/config/field.env}"

if [[ -f "${FIELD_CONFIG}" ]]; then
  # field.env supplies defaults, not overrides. Sourcing it with `set -a`
  # exports every key in it, which would silently clobber anything the
  # caller put on the command line - and the caller is often the Windows
  # console app passing OPERATOR_CONSOLE_URL for the machine it is actually
  # running on. Remember the caller's values for the file's own keys and
  # put them back afterwards, so the command line always wins.
  CALLER_ENV=()
  while IFS= read -r key; do
    [[ -z "${key}" ]] && continue
    if [[ -n "${!key+set}" ]]; then
      CALLER_ENV+=("${key}=${!key}")
    fi
  done < <(sed -nE 's/^[[:space:]]*(export[[:space:]]+)?([A-Za-z_][A-Za-z0-9_]*)=.*/\2/p' \
             "${FIELD_CONFIG}")

  set -a
  # shellcheck disable=SC1090
  source "${FIELD_CONFIG}"
  set +a

  for kv in ${CALLER_ENV+"${CALLER_ENV[@]}"}; do
    export "${kv?}"
    echo "using ${kv%%=*} from the command line, not ${FIELD_CONFIG##*/}"
  done
else
  echo "Missing ${FIELD_CONFIG}"
  echo "Copy config/field.env.example to config/field.env and edit it."
  exit 1
fi

# The console used to be named for one scanner vendor. These are the old
# environment names; a field.env that still uses them keeps working, and
# says so once rather than silently doing nothing.
declare -A RENAMED=(
  [TRIMBLE_WINDOWS_BRIDGE]=OPERATOR_CONSOLE_BRIDGE
  [TRIMBLE_WINDOWS_URL]=OPERATOR_CONSOLE_URL
  [TRIMBLE_REFERENCE_SCAN_ON_START]=OPERATOR_CONSOLE_REFERENCE_SCAN_ON_START
  [TRIMBLE_SCAN_TIMEOUT_SEC]=OPERATOR_CONSOLE_SCAN_TIMEOUT_SEC
)
for old_name in "${!RENAMED[@]}"; do
  new_name="${RENAMED[${old_name}]}"
  if [[ -n "${!old_name:-}" && -z "${!new_name:-}" ]]; then
    export "${new_name}=${!old_name}"
    echo "NOTE: ${old_name} is now ${new_name}; using it, but rename it in field.env"
  fi
done

set +u
source /opt/ros/jazzy/setup.bash
set -u
if [[ ! -f "${WORKSPACE_ROOT}/install/setup.bash" ]]; then
  echo "Workspace is not built. Run: colcon build --symlink-install"
  exit 1
fi
# shellcheck disable=SC1091
set +u
source "${WORKSPACE_ROOT}/install/setup.bash"
set -u

export ROS_LOG_DIR="${ROS_LOG_DIR:-${WORKSPACE_ROOT}/log/field}"
mkdir -p "${ROS_LOG_DIR}"

cd "${WORKSPACE_ROOT}"

"${WORKSPACE_ROOT}/scripts/field_preflight.sh" "${MODE}"

# RViz needs a display server. Started over SSH there is none, so it
# aborts a few seconds in and prints a process-has-died error that reads
# like the pipeline broke - when in fact only the viewer did. Drop it to
# a one-line notice instead.
enable_rviz="${ENABLE_RVIZ:-false}"
if [[ "${enable_rviz}" == "true" && -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
  echo "NOTE: rviz is enabled but no display is attached (this is an SSH"
  echo "      session). Skipping it; everything else runs as normal. To see"
  echo "      the map, run rviz2 from a terminal on the Jetson's own screen."
  enable_rviz=false
fi

cloud_recorder="${CLOUD_RECORDER:-false}"
accumulate="${MAP_ACCUMULATE:-true}"
use_tf_scan_origin="${MAP_USE_TF_SCAN_ORIGIN:-true}"
spot_localization="${SPOT_LOCALIZATION:-false}"
mission_manager="${MISSION_MANAGER:-false}"
map_depth_enabled="${MAP_DEPTH_ENABLED:-false}"
spot_depth_cloud="${SPOT_DEPTH_CLOUD:-false}"
occupancy_map="${OCCUPANCY_MAP:-false}"
infrastructure_planner="${INFRASTRUCTURE_PLANNER:-false}"
scan_planner="${SCAN_PLANNER:-false}"
robot_world_frame="${ROBOT_WORLD_FRAME:-vision}"
fused_localization="${FUSED_LOCALIZATION:-false}"
if [[ "${MODE}" == "mission" || "${MODE}" == "test" ]]; then
  # The field pipeline. Spot's own five stereo depth cameras are the only
  # sensor that builds the occupancy map, and localization is Spot's
  # drift-corrected 'vision' frame, which is its own visual odometry. Spot's
  # leg/joint-encoder ('odom') kinematics are deliberately NOT used for
  # localization at all. The planner explores frontiers to map a bounded
  # radius, the scan planner picks the best vantages and triggers the X7,
  # and the mission manager walks the robot home. No object detection is
  # involved in where the robot goes.
  spot_localization="${SPOT_LOCALIZATION:-true}"
  robot_world_frame="${ROBOT_WORLD_FRAME:-vision}"
  mission_manager="${MISSION_MANAGER:-true}"
  map_depth_enabled="${MAP_DEPTH_ENABLED:-true}"
  spot_depth_cloud="${SPOT_DEPTH_CLOUD:-true}"
  occupancy_map="${OCCUPANCY_MAP:-true}"
  infrastructure_planner="${INFRASTRUCTURE_PLANNER:-true}"
  scan_planner="${SCAN_PLANNER:-true}"
  # On by default for a real run: it is the only record of what the cameras
  # saw, it costs one voxel filter per frame, and a mission you cannot look
  # at afterwards is a mission you cannot check.
  cloud_recorder="${CLOUD_RECORDER:-true}"
else
  # Bench forces the driving half OFF rather than defaulting it off.
  # field.env holds the mission's settings, and every value above is a
  # ${VAR:-default}, so without this the config would switch the planners
  # and the mission manager straight back on and a "reduced bringup" would
  # quietly be a mission.
  occupancy_map=false
  infrastructure_planner=false
  scan_planner=false
  mission_manager=false
  ROBOT_GOAL_BRIDGE=false
  cloud_recorder=false
fi

if [[ "${MODE}" == "test" ]]; then
  # A rehearsal: everything above is the real mission -- Spot's five depth
  # cameras, the real map, the real planners -- and only the last step is
  # withheld. The goal bridge is forced ON so the goal maths actually runs
  # against Spot's live snapshot, and forced onto the recording backend so
  # what comes out is a journal line rather than a walk. Both are forced,
  # not defaulted, because field.env holds the mission's settings and would
  # otherwise turn a rehearsal back into a real one.
  ROBOT_GOAL_BRIDGE=true
  ROBOT_GOAL_BACKEND=spot_sdk_record
  # Standing and powering on are motion too. The recording backend returns
  # before it could reach either, so these are belt and braces -- but a
  # reader asking "can this move the robot?" should find no in every place
  # they look.
  SPOT_AUTO_POWER_ON=false
  SPOT_STAND_BEFORE_MOVE=false
fi

# Fused localization: an EKF blends Spot's vision pose with the navX IMU.
# When on, the Spot bridge streams odometry only and the EKF owns the
# world->base TF, and the navX bridge is brought up by default.
if [[ "${fused_localization}" == "true" ]]; then
  spot_publish_tf=false
  navx_imu="${NAVX_IMU:-true}"
else
  spot_publish_tf=true
  navx_imu="${NAVX_IMU:-false}"
fi

# Everything below has exactly one default, and it lives in the launch file.
# An entry here is forwarded only when the operator actually set it in
# field.env, so a value never exists in two places waiting to disagree.
FORWARD=(
  spot_depth_image_sources spot_depth_min_range_m spot_depth_max_range_m
  spot_depth_publish_rate_hz spot_depth_decimate spot_depth_max_points_per_cloud
  spot_depth_min_height_m spot_depth_max_height_m spot_depth_standing_height_m
  spot_depth_ground_slope_tolerance spot_depth_publish_free_rays spot_depth_free_ray_decimate
  spot_depth_max_free_rays_per_cloud spot_depth_publish_source_index spot_payload_guid
  spot_payload_secret navigation_base_frame operator_console_bridge
  operator_console_url operator_console_reference_scan_on_start map_depth_points_topic
  map_depth_max_range_m map_depth_min_z map_depth_max_z
  map_depth_max_free_rays_per_update map_depth_sensor_frame navigation_target_frame
  map_obstacle_hits_to_occupy map_obstacle_hit_ceiling map_obstacle_miss_decay
  infrastructure_goal_cooldown_sec exploration_radius_m exploration_use_travel_distance
  exploration_max_goal_travel_m planner_min_frontier_distance_m planner_min_frontier_cluster_cells
  planner_travel_decay_m scan_max_stations scan_min_separation_m
  scan_min_separation_floor_m scan_openness_radius_m scan_min_openness
  scan_centrality_scale_m scan_max_leg_travel_m scan_travel_grid_resolution_m
  scan_landmark_range_m scan_landmark_ray_count scan_min_shared_view_fraction
  exploration_travel_grid_resolution_m map_resolution map_depth_update_period_sec
  map_depth_max_points_per_update mission_no_frontier_patience_sec
  mission_breadcrumb_min_spacing_m mission_scan_phase_enabled
  mission_return_stall_sec mission_return_leg_attempts
  planner_planning_period_sec planner_heading_weight goal_preempt_distance_m
  trajectory_poll_sec arrival_settle_sec
  scan_leg_timeout_sec scan_settle_sec
  scan_min_shared_landmark_extent_m scan_min_shared_landmark_spread_m scan_min_shared_bearing_sectors
  scan_landmark_sector_count scan_reference_scan_at_start scan_candidate_spacing_m
  scan_max_station_candidates scan_wait_timeout_sec spot_frame
  spot_odom_topic navx_mode navx_imu_topic
  navx_input_imu_topic navx_serial_port navx_serial_baud
  mission_summary_path mission_max_stations mission_max_excursion_m
  mission_duration_sec mission_home_position_tolerance_m operator_console_scan_timeout_sec
  robot_goal_bridge robot_goal_backend spot_command_url
  spot_ip spot_username spot_password
  spot_command_frame spot_goal_duration_sec spot_arrival_timeout_sec
  spot_auto_power_on spot_stand_before_move arrival_check_source
  spot_force_take_lease
  arrival_base_frame arrival_position_tolerance_m arrival_yaw_tolerance_rad
  arrival_stable_sec robot_goal_journal_path record_walk_speed_mps
  record_turn_speed_radps record_output_root record_session_name
  record_voxel_size_m record_max_points_per_frame record_every_n
  record_free_rays record_autosave_every_frames record_max_session_megabytes
  record_min_frame_spacing_m record_idle_frame_period_sec
)

# ROS launch guesses a value's type from how it is written, and the nodes
# declare their parameters strictly: EXPLORATION_RADIUS_M=15 arrives as the
# integer 15, the planner expects a float, and rclpy refuses to start the
# node at all. The launch file already says which settings are floats - their
# defaults have a decimal point - so a whole number given for one of those is
# written as 15.0 before it is forwarded. This covers field.env and anything
# the console passes on the command line.
LAUNCH_FILE="${WORKSPACE_ROOT}/src/defect_detection/launch/defect_detection.launch.xml"
declare -A FLOAT_ARG=()
if [[ -f "${LAUNCH_FILE}" ]]; then
  while IFS= read -r name; do
    FLOAT_ARG["${name}"]=1
  done < <(sed -nE 's/.*<arg name="([a-z_0-9]+)" default="-?[0-9]+\.[0-9]+".*/\1/p' \
             "${LAUNCH_FILE}")
fi

ARGS=()
for arg in "${FORWARD[@]}"; do
  var="${arg^^}"
  value="${!var:-}"
  [[ -z "${value}" ]] && continue
  if [[ -n "${FLOAT_ARG[${arg}]:-}" && "${value}" =~ ^-?[0-9]+$ ]]; then
    value="${value}.0"
  fi
  ARGS+=("${arg}:=${value}")
done

# Derived from the mode and from each other, so always passed explicitly.
ARGS+=(
  spot_depth_cloud:="${spot_depth_cloud}"
  occupancy_map:="${occupancy_map}"
  map_depth_enabled:="${map_depth_enabled}"
  map_accumulate:="${accumulate}"
  map_use_tf_scan_origin:="${use_tf_scan_origin}"
  infrastructure_planner:="${infrastructure_planner}"
  scan_planner:="${scan_planner}"
  mission_manager:="${mission_manager}"
  spot_localization:="${spot_localization}"
  spot_publish_tf:="${spot_publish_tf}"
  robot_world_frame:="${robot_world_frame}"
  fused_localization:="${fused_localization}"
  navx_imu:="${navx_imu}"
  cloud_recorder:="${cloud_recorder}"
  rviz:="${enable_rviz}"
)

exec ros2 launch defect_detection defect_detection.launch.xml "${ARGS[@]}"

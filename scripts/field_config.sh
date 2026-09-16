# shellcheck shell=bash
# Sourced, not run. Loads the field configuration in layers:
#
#   config/site.env         in git    the mission's settings - change by pushing
#   config/local.env        ignored   optional overrides for one robot
#   config/credentials.env  ignored   Spot's login, created once per robot
#
# Later files override earlier ones, and anything already in the caller's
# environment overrides all of them (the console passes a few settings on
# the command line).
#
# Settings and credentials are separate files because git cannot treat one
# file both ways. A tracked file edited on the robot makes every pull that
# touches it refuse, so the robot silently keeps running old code; an
# ignored file never receives the settings pushed to it.
#
# Expects WORKSPACE_ROOT to be set.

FIELD_CONFIG_DIR="${WORKSPACE_ROOT}/config"

# The files to read, in load order. FIELD_CONFIG replaces site.env, for
# testing a different set of settings.
field_config_files() {
  printf '%s\n' "${FIELD_CONFIG:-${FIELD_CONFIG_DIR}/site.env}"
  # The old single-file layout. Still read, so an un-migrated robot keeps
  # running, but it overrides site.env wholesale - see load_field_config.
  if [[ -z "${FIELD_CONFIG:-}" && -f "${FIELD_CONFIG_DIR}/field.env" ]]; then
    printf '%s\n' "${FIELD_CONFIG_DIR}/field.env"
  fi
  printf '%s\n' "${FIELD_CONFIG_DIR}/local.env" "${FIELD_CONFIG_DIR}/credentials.env"
}

_field_config_keys() {
  local file
  for file in "$@"; do
    [[ -f "${file}" ]] || continue
    sed -nE 's/^[[:space:]]*(export[[:space:]]+)?([A-Za-z_][A-Za-z0-9_]*)=.*/\2/p' "${file}"
  done | sort -u
}

# Export every setting. Returns non-zero, having said why, if the settings
# file itself is missing.
load_field_config() {
  local files=() file key kv
  mapfile -t files < <(field_config_files)

  if [[ ! -f "${files[0]}" ]]; then
    echo "Missing ${files[0]}"
    echo "It is part of the repository; run 'git pull' in ${WORKSPACE_ROOT}."
    return 1
  fi
  if [[ -z "${FIELD_CONFIG:-}" && -f "${FIELD_CONFIG_DIR}/field.env" ]]; then
    echo "WARN: config/field.env is the old single-file config. Every setting in it"
    echo "      overrides config/site.env, so settings pushed from git will not take"
    echo "      effect. Move SPOT_USERNAME/SPOT_PASSWORD to config/credentials.env and"
    echo "      delete config/field.env."
  fi

  # Remember what the caller already set, so a file cannot clobber it.
  local from_caller=()
  while IFS= read -r key; do
    [[ -n "${key}" && -n "${!key+set}" ]] && from_caller+=("${key}=${!key}")
  done < <(_field_config_keys "${files[@]}")

  set -a
  for file in "${files[@]}"; do
    [[ -f "${file}" ]] || continue
    # shellcheck disable=SC1090
    source "${file}"
  done
  set +a

  for kv in ${from_caller+"${from_caller[@]}"}; do
    export "${kv?}"
    echo "using ${kv%%=*} from the command line, not config"
  done
  export FIELD_CONFIG_LOADED=1
}

# One setting's value, read without sourcing anything - so a helper that only
# needs ROS_DOMAIN_ID does not pull Spot's password into its environment.
field_config_value() {
  local key="$1" value="" file found
  while IFS= read -r file; do
    [[ -f "${file}" ]] || continue
    found="$(sed -nE "s/^[[:space:]]*(export[[:space:]]+)?${key}=(.*)$/\\2/p" "${file}" | tail -1)"
    [[ -n "${found}" ]] && value="${found}"
  done < <(field_config_files)
  printf '%s' "${value}"
}

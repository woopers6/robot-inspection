#!/usr/bin/env bash
# Print which code this Jetson is about to run, and when it last pulled.
#
#   ./scripts/code_version.sh
#
# field_preflight.sh runs this first, so every Start Mission opens with it in
# the console's Mission Log. It is the check that the pull-on-startup script
# actually did something: the commit should be the one you just pushed, and
# "last pulled" should be minutes old, not days.
#
# Informational only - it never stops a mission from starting.

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

say() { printf 'CODE: %s\n' "$*"; }
warn() { printf 'WARN: %s\n' "$*"; }

ago() {
  local seconds=$(( $(date +%s) - $1 ))
  if (( seconds < 0 )); then echo "in the future (check the Jetson clock)"
  elif (( seconds < 90 )); then echo "${seconds}s ago"
  elif (( seconds < 5400 )); then echo "$(( seconds / 60 )) min ago"
  elif (( seconds < 172800 )); then echo "$(( seconds / 3600 )) h ago"
  else echo "$(( seconds / 86400 )) days ago"
  fi
}

if ! command -v git >/dev/null 2>&1; then
  warn 'git is not installed; cannot report which code is running'
  exit 0
fi

if ! error="$(git -C "${ROOT}" rev-parse HEAD 2>&1 >/dev/null)"; then
  if [[ "${error}" == *"dubious ownership"* ]]; then
    # Typical when the startup pull runs as root and leaves root-owned files.
    warn "git refuses to read ${ROOT}: it is owned by another user"
    warn "  fix: git config --global --add safe.directory ${ROOT}"
    warn "  (or make the startup pull run as $(id -un))"
  else
    warn "${ROOT} is not a git checkout; cannot report which code is running"
  fi
  exit 0
fi

git_() { git -C "${ROOT}" "$@" 2>/dev/null; }

branch="$(git_ rev-parse --abbrev-ref HEAD)"
short="$(git_ log -1 --format=%h)"
subject="$(git_ log -1 --format=%s)"
committed="$(git_ log -1 --format=%ct)"
author="$(git_ log -1 --format=%an)"
say "running ${short} \"${subject}\" on ${branch}"
say "  committed $(date -d "@${committed}" '+%Y-%m-%d %H:%M') ($(ago "${committed}")) by ${author}"

# FETCH_HEAD is rewritten by every successful fetch, including a pull that
# found nothing new, so its age is when the startup pull last really ran.
fetch_head="$(git_ rev-parse --git-path FETCH_HEAD)"
[[ "${fetch_head}" = /* ]] || fetch_head="${ROOT}/${fetch_head}"
if [[ -f "${fetch_head}" ]]; then
  fetched="$(stat -c %Y "${fetch_head}")"
  say "  last pulled $(date -d "@${fetched}" '+%Y-%m-%d %H:%M') ($(ago "${fetched}"))"
  if (( $(date +%s) - fetched > 86400 )); then
    warn 'no successful pull in over a day - the startup pull is not reaching GitHub'
    warn '  (on Spot'"'"'s network there is no internet; it can only pull at boot on another network)'
  fi
else
  fetched=''
  warn 'this checkout has never pulled; the startup pull has not run successfully'
fi

# Compared with origin as of that pull; nothing here touches the network.
# Without a pull there is nothing meaningful to compare against.
if [[ -n "${fetched}" ]] && counts="$(git_ rev-list --left-right --count HEAD...@{upstream})"; then
  read -r ahead behind <<< "${counts}"
  if (( behind > 0 )); then
    warn "${behind} commit(s) behind $(git_ rev-parse --abbrev-ref @{upstream}) - the pull fetched but did not update"
    warn '  usually local edits blocking it; see below'
  elif (( ahead > 0 )); then
    say "  ${ahead} local commit(s) not on $(git_ rev-parse --abbrev-ref @{upstream})"
  else
    say "  matches $(git_ rev-parse --abbrev-ref @{upstream}) as of that pull"
  fi
fi

# A tracked file edited on the Jetson makes `git pull` refuse whenever the
# same file changes upstream - a config file with credentials typed into it, most
# often - and the robot quietly keeps running old code.
changed="$(git_ status --porcelain --untracked-files=no | awk '{print $2}' | paste -sd ' ')"
if [[ -n "${changed}" ]]; then
  warn "local edits to tracked files: ${changed}"
  warn '  a pull that changes these files upstream will refuse and leave old code in place'
fi
exit 0

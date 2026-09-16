#!/usr/bin/env bash
set -euo pipefail

WORKSPACE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "ROS 2 Jazzy is not installed at /opt/ros/jazzy."
  exit 1
fi

source /opt/ros/jazzy/setup.bash
cd "${WORKSPACE_ROOT}"

python3 -m pip install \
  --user \
  --break-system-packages \
  -r requirements-field.txt

if command -v rosdep >/dev/null 2>&1; then
  rosdep install \
    --from-paths src \
    --ignore-src \
    --rosdistro jazzy \
    -y
else
  echo "rosdep is unavailable; install ROS package dependencies manually."
fi

colcon build --symlink-install

# Settings come from config/site.env, which is in git. Only the login is
# local, and it is created empty so there is an obvious place to put it.
if [[ ! -f config/credentials.env ]]; then
  cp config/credentials.env.example config/credentials.env
  chmod 600 config/credentials.env
  echo "Created config/credentials.env. Put Spot's username and password in it."
fi

echo "Bootstrap complete."

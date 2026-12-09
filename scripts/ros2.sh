#!/usr/bin/env bash
# Run a ros2 CLI command inside the bridge container.
# Example: bash scripts/ros2.sh topic echo /odom
set -euo pipefail
cd "$(dirname "$0")/.."

if [[ $# -lt 1 ]]; then
  echo "usage: bash scripts/ros2.sh topic list" >&2
  exit 1
fi

tty_flag=()
if [[ ! -t 0 ]]; then
  tty_flag=(-T)
fi

exec docker compose exec "${tty_flag[@]}" bridge bash -lc \
  'source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && exec ros2 "$@"' \
  ros2 "$@"

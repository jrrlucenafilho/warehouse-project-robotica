#!/usr/bin/env bash
# Print the complete TF tree of the running simulation as ASCII.
#
# Usage:
#   ./scripts/tf_tree.sh
#   ./scripts/tf_tree.sh --ros-args -p duration_sec:=6.0
set -eo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT"
if [ "$(basename "$(dirname "$ROOT")")" = "src" ]; then
  WS="$(dirname "$(dirname "$ROOT")")"
fi

if [ ! -f "$WS/install/setup.bash" ]; then
  echo "Ambiente nao compilado. Rode ./scripts/build.sh primeiro." >&2
  exit 1
fi

cd "$WS"
# ROS setup scripts reference variables that may be unset (COLCON_TRACE).
set +u
# shellcheck disable=SC1090
source "$WS/install/setup.bash"
exec ros2 run warehouse_robotica tf_tree "$@"

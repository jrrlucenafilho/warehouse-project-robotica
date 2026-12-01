#!/usr/bin/env bash
# Launch the full demonstration from any directory.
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

# Run from the workspace root so relative maps/logs and the default arguments
# resolve consistently no matter where the script was called from.
cd "$WS"

# ROS setup scripts reference variables that may be unset (e.g. COLCON_TRACE),
# so nounset (-u) must be off while sourcing.
set +u
# shellcheck disable=SC1090
source "$WS/install/setup.bash"
exec ros2 launch warehouse_robotica solution.launch.py "$@"

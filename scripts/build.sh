#!/usr/bin/env bash
# Build the workspace that contains this repository.
#
# If the repository is at <ws>/src/warehouse-project-robotica, the workspace
# root is <ws>.  If it is standalone, the repository root itself is the
# workspace root (it contains src/warehouse_task_challenge and
# src/warehouse_robotica).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$ROOT"
if [ "$(basename "$(dirname "$ROOT")")" = "src" ]; then
  WS="$(dirname "$(dirname "$ROOT")")"
fi

cd "$WS"

if [ ! -d "$WS/src/aws_robomaker_small_warehouse_world" ] && \
   [ ! -d "$ROOT/src/aws_robomaker_small_warehouse_world" ]; then
  echo "AVISO: o pacote aws_robomaker_small_warehouse_world nao foi encontrado."
  echo "Clone a branch ros2 em $WS/src/aws_robomaker_small_warehouse_world"
  echo "ou em $ROOT/src/aws_robomaker_small_warehouse_world."
fi

echo "== rosdep =="
rosdep install --from-paths "$WS/src" --ignore-src -r -y || true

echo "== colcon build =="
colcon build --symlink-install

echo
echo "Build concluido. Agora execute:"
echo "  source $WS/install/setup.bash"

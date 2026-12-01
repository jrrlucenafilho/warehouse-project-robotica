#!/usr/bin/env bash
# Run the pure-Python planner tests (no ROS/Gazebo required).
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT/src/warehouse_robotica"
PYTHONPATH=. python3 -m unittest discover -s test -v

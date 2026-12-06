#!/usr/bin/env bash
# Launch the full demonstration from any directory.
#
# Every run is logged to <ws>/log/runs/<date-time>/:
#   terminal.log  everything printed on the terminal (colour codes removed)
#   ros/          launch.log plus one log file per node (ROS_LOG_DIR)
#   run_info.txt  date, git commit, launch arguments and the exit code
# <ws>/log/runs/latest always points at the most recent run.
# Set RUN_LOGS=0 to launch without saving anything.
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

# DDS: with Fast DDS (Humble's default) a loaded Nav2 node sometimes stopped
# receiving AMCL's map->odom for good (controller_server: "Transform data too
# old"; planner_server: "Resulting plan has 0 poses").  Cyclone DDS is used
# when installed (sudo apt install ros-humble-rmw-cyclonedds-cpp); otherwise
# Fast DDS without shared memory (scripts/fastdds_udp_only.xml), which at
# least fixed the controller case.  An RMW chosen by the caller is kept;
# FASTDDS_SHM=1 restores plain Fast DDS.
DDS_TRANSPORT="padrao"
if [ -z "${RMW_IMPLEMENTATION:-}" ] && [ "${FASTDDS_SHM:-0}" != "1" ] \
   && [ -f /opt/ros/humble/lib/librmw_cyclonedds_cpp.so ]; then
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
fi
if [ "${RMW_IMPLEMENTATION:-}" = "rmw_cyclonedds_cpp" ]; then
  DDS_TRANSPORT="Cyclone DDS"
elif [ "${FASTDDS_SHM:-0}" != "1" ] && [ -z "${FASTRTPS_DEFAULT_PROFILES_FILE:-}" ] \
   && { [ -z "${RMW_IMPLEMENTATION:-}" ] || [ "$RMW_IMPLEMENTATION" = "rmw_fastrtps_cpp" ]; }; then
  export FASTRTPS_DEFAULT_PROFILES_FILE="$ROOT/scripts/fastdds_udp_only.xml"
  DDS_TRANSPORT="Fast DDS so UDP (sem memoria compartilhada)"
fi

if [ "${RUN_LOGS:-1}" = "0" ]; then
  exec ros2 launch warehouse_robotica solution.launch.py "$@"
fi

RUN_DIR="$WS/log/runs/$(date +%Y-%m-%d_%H-%M-%S)"
mkdir -p "$RUN_DIR/ros"
ln -sfn "$(basename "$RUN_DIR")" "$WS/log/runs/latest" 2>/dev/null || true

{
  echo "inicio:     $(date '+%Y-%m-%d %H:%M:%S')"
  echo "commit:     $(git -C "$ROOT" rev-parse --short HEAD 2>/dev/null || echo '?')"
  echo "alteracoes: $(git -C "$ROOT" status --porcelain 2>/dev/null | wc -l) arquivo(s) modificado(s)"
  echo "argumentos: $*"
  echo "dds:        $DDS_TRANSPORT"
} > "$RUN_DIR/run_info.txt"

export ROS_LOG_DIR="$RUN_DIR/ros"
# Output goes through a pipe, so keep ROS colours on the terminal and make
# Python flush every line (otherwise the log lags behind the simulation).
export RCUTILS_COLORIZED_OUTPUT=1
export PYTHONUNBUFFERED=1

echo "Logs desta execucao: $RUN_DIR"

# Ctrl+C must reach ros2 launch (so the nodes shut down cleanly and their last
# messages are logged) without killing this script or tee.  A non-empty trap
# keeps bash alive and still gives the children the default SIGINT handler.
trap ':' INT
set +e
ros2 launch warehouse_robotica solution.launch.py "$@" 2>&1 \
  | tee -i "$RUN_DIR/terminal.log"
status=${PIPESTATUS[0]}
trap - INT

sed -i 's/\x1b\[[0-9;]*m//g' "$RUN_DIR/terminal.log"
{
  echo "fim:        $(date '+%Y-%m-%d %H:%M:%S')"
  echo "saida:      $status"
} >> "$RUN_DIR/run_info.txt"

echo
echo "Logs salvos em: $RUN_DIR"
echo "  terminal.log  saida completa do terminal"
echo "  ros/          launch.log e um log por no (planejador, Nav2, AMCL, avaliador...)"
exit "$status"

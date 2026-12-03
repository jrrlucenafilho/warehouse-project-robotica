#!/usr/bin/env bash
# Kill every process left behind by a previous simulation run.
#
# A crashed launch (or `kill -9` on the launch parent) leaves gzserver, the
# challenge evaluator, the dynamic-obstacle manager and the Nav2 nodes alive.
# Those orphans keep publishing /challenge04/mission (often already in the
# DYNAMIC phase), keep moving the carts and keep answering lifecycle service
# calls, which produces phantom missions, an empty RViz and endless
# relocalisation.  Always run this before a scored run.
#
# Bracketed patterns keep the script from matching its own command line.
set +e

pkill -9 -f '[w]arehouse_robotica/' 2>/dev/null
pkill -9 -f '[w]arehouse_task_challenge/lib' 2>/dev/null
pkill -9 -f '[n]av2_' 2>/dev/null
pkill -9 -f '[t]ask_planner' 2>/dev/null
pkill -9 -f '[s]tartup_supervisor' 2>/dev/null
pkill -9 -f '[r]obot_state_publisher' 2>/dev/null
pkill -9 -f '[s]pawn_entity' 2>/dev/null
pkill -9 -f '[s]lam_toolbox' 2>/dev/null
pkill -9 -f '[r]os2 launch warehouse' 2>/dev/null
pkill -9 -f '[r]viz2' 2>/dev/null
pkill -9 -f '[r]qt_console' 2>/dev/null
killall -9 gzserver gzclient 2>/dev/null

sleep 2

left=$(ps -eo args | grep -E "warehouse_task_challenge/lib|nav2_|task_planner|gzserver|gzclient|rviz2|rqt_console" | grep -v grep | wc -l)
if [ "$left" -gt 0 ]; then
  echo "Aviso: ainda existem $left processo(s) da simulacao." >&2
  ps -eo pid,args | grep -E "warehouse_task_challenge/lib|nav2_|task_planner|gzserver|gzclient|rviz2|rqt_console" | grep -v grep >&2
  exit 1
fi
echo "Ambiente limpo."

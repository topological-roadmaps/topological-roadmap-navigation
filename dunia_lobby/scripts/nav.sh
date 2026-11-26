#!/usr/bin/env bash
# Nav2 di dunia lobby (jalankan lobi.sh dulu):  scripts/nav.sh <planner> <controller> [rviz:=true] [seed:=1]
#   planner: dbl_gng | gng | prm | voronoi | smac | navfn | dijkstra | thetastar     controller: mppi | dwb | teb
source "$(dirname "$0")/env.sh"
exec ros2 launch lobby_sim nav_lobby.launch.py planner:="${1:-dbl_gng}" controller:="${2:-mppi}" "${@:3}"

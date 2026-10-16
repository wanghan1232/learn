#!/usr/bin/env bash
set -euo pipefail

map_name="${1:?用法: $0 <地图名称>}"
if [[ "$map_name" == */* ]]; then
  echo "地图名称不能包含目录分隔符。" >&2
  exit 2
fi

ros2 run nav2_map_server map_saver_cli -f "src/rm_nav_bringup/map/${map_name}"

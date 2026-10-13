#!/usr/bin/env bash

set -euo pipefail

MAP_DIR="/home/agilex/robot1_lite_nav_ws/src/tracer_ros2/tracer_bringup/maps"
PCD_DIR="/home/agilex/robot1_lite_nav_ws/src/tracer_ros2/tracer_bringup/pcd"

mkdir -p "$MAP_DIR" "$PCD_DIR"

echo "正在保存二维地图到 $MAP_DIR/map.yaml 和 $MAP_DIR/map.pgm ..."
ros2 run nav2_map_server map_saver_cli -f "$MAP_DIR/map"

echo "正在请求 FAST-LIO 保存点云地图到 $PCD_DIR/map.pcd ..."
ros2 service call /map_save std_srvs/srv/Trigger


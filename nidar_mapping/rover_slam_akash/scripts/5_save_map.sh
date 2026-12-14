#!/bin/bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
ros2 run nav2_map_server map_saver_cli -f "$ROOT/maps/rover_map_$(date +%H%M)" --ros-args -p use_sim_time:=true

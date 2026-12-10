#!/bin/bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
ros2 run rviz2 rviz2 -d "$ROOT/rviz/mapping.rviz" --ros-args -p use_sim_time:=true

#!/bin/bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
python3 "$ROOT/scripts/auto_explore.py" --ros-args -p use_sim_time:=true -p max_time:=900.0

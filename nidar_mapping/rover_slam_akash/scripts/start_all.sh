#!/bin/bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
"$ROOT/scripts/stop_all.sh" >/dev/null 2>&1
sleep 2

echo "[A] Starting Gazebo..."
gnome-terminal --title="1 GAZEBO" -- bash -c "$ROOT/scripts/1_gazebo.sh; exec bash"
for i in $(seq 1 60); do gz topic -l 2>/dev/null | grep -qx "/scan" && break; sleep 2; done
gz topic -l 2>/dev/null | grep -qx "/scan" || { echo "Gazebo did not start. Stop."; exit 1; }
sleep 5

echo "[B] Starting SLAM (this checks 5 stages itself)..."
gnome-terminal --title="2 SLAM" -- bash -c "$ROOT/scripts/2_slam.sh; exec bash"
OK=0
for i in $(seq 1 40); do
  timeout 5 ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable --field info >/dev/null 2>&1 && { OK=1; break; }
  sleep 3
done
[ "$OK" = 1 ] || { echo "SLAM produced no map. Look at the '2 SLAM' window for FAIL at stage and send it to Claude."; exit 1; }

echo "[C] Starting RViz..."
gnome-terminal --title="3 RVIZ" -- bash -c "$ROOT/scripts/4_rviz.sh; exec bash"
sleep 10

echo "[D] Starting autonomous rover..."
gnome-terminal --title="4 ROVER" -- bash -c "$ROOT/scripts/3_auto.sh; exec bash"
echo "Running. Wait for 'DONE' in the '4 ROVER' window, then run: ~/nidar_slam/scripts/5_save_map.sh"

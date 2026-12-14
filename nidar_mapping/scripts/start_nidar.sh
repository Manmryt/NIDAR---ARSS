#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

cleanup() {
  echo "Stopping NIDAR simulation stack..."
  pkill -P $$ 2>/dev/null || true
  pkill -9 -f "gz sim|ruby.*gz|slam_toolbox|lidar_survivor_detector|auto_scan_trigger|dual_mode_lidar|parameter_bridge|robot_state_publisher" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

echo "[1/5] Starting Gazebo + Drone + Servo LiDAR..."
ros2 launch nidar_drone_description sim.launch.py > /tmp/nidar_sim.log 2>&1 &

echo "[2/5] Waiting for /scan_2d from Gazebo..."
for i in $(seq 1 40); do
  if timeout 2 ros2 topic echo /scan_2d --once --no-arr >/dev/null 2>&1; then
    echo "  -> /scan_2d is LIVE!"
    break
  fi
  sleep 1
done

echo "[3/5] Starting 2D SLAM (slam_toolbox)..."
ros2 launch slam_toolbox online_async_launch.py \
  use_sim_time:=true \
  slam_params_file:=$HOME/ros2_ws/src/NIDAR---ARSS/nidar_mapping/config/slam_drone.yaml \
  > /tmp/nidar_slam.log 2>&1 &

echo "[4/5] Waiting for /map and map frame..."
for i in $(seq 1 30); do
  if timeout 2 ros2 topic echo /map --once --no-arr --qos-durability transient_local >/dev/null 2>&1; then
    echo "  -> /map is LIVE!"
    break
  fi
  sleep 1
done

echo "[5/5] Starting 3D Survivor Detector, Auto Servo Trigger, and RViz2..."
python3 ~/ros2_ws/src/NIDAR---ARSS/nidar_mapping/scripts/lidar_survivor_detector.py --ros-args \
  -p use_sim_time:=true -p entry_x:=4.725 -p entry_y:=-6.825 \
  -p entry_col:=11 -p entry_row:=0 -p z_min_rel:=0.19 -p min_cluster_pts:=12 &

python3 ~/ros2_ws/src/NIDAR---ARSS/nidar_mapping/scripts/auto_scan_trigger.py --ros-args \
  -p use_sim_time:=true -p trigger_mode:=timer -p interval_sec:=15.0 &

echo "=== STACK READY! Now run autonomous_explorer.py in Terminal 2 ==="
rviz2 -d ~/ros2_ws/nidar.rviz

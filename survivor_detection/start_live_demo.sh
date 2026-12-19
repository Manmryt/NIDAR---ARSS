#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

cleanup() {
  echo ""
  echo "Stopping all simulation processes..."
  pkill -9 -f "gz sim|rviz2|slam_toolbox|non_wall_detector|autonomous_explorer|auto_scan_trigger|ros_gz|dual_mode_lidar|robot_state_publisher" 2>/dev/null || true
  exit 0
}
trap cleanup INT TERM

echo "[1/7] Cleaning old processes..."
pkill -9 -f "gz sim|rviz2|slam_toolbox|non_wall_detector|autonomous_explorer|auto_scan_trigger|ros_gz|dual_mode_lidar|robot_state_publisher" 2>/dev/null || true
sleep 1

export GZ_VERSION=harmonic
source /opt/ros/humble/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash
[ -f ~/drone_lidar_ws/install/local_setup.bash ] && source ~/drone_lidar_ws/install/local_setup.bash

SIM_LAUNCH=$(find ~/ros2_ws ~/drone_lidar_ws -path "*nidar_drone_description*sim.launch.py" 2>/dev/null | head -n 1)
EXPLORER=$(find ~/ros2_ws ~/drone_lidar_ws -name "autonomous_explorer.py" 2>/dev/null | head -n 1)
TRIGGER=$(find ~/ros2_ws ~/drone_lidar_ws -name "auto_scan_trigger.py" 2>/dev/null | head -n 1)

if [ -z "$SIM_LAUNCH" ] || [ -z "$EXPLORER" ] || [ -z "$TRIGGER" ]; then
  echo "ERROR: Missing file -> SIM_LAUNCH='$SIM_LAUNCH' EXPLORER='$EXPLORER' TRIGGER='$TRIGGER'"
  exit 1
fi

echo "[2/7] Launching Gazebo ($SIM_LAUNCH)..."
ros2 launch "$SIM_LAUNCH" > /tmp/nidar_gazebo.log 2>&1 &

echo "      Waiting for /scan_2d..."
for i in $(seq 1 40); do
  if ros2 topic list 2>/dev/null | grep -q "^/scan_2d$"; then
    echo "      /scan_2d is live!"
    break
  fi
  sleep 1
done

echo "[3/7] Launching slam_toolbox..."
cat << 'YAML' > /tmp/slam_live.yaml
slam_toolbox:
  ros__parameters:
    use_sim_time: true
    odom_frame: odom
    map_frame: map
    base_frame: base_link
    scan_topic: /scan_2d
    mode: mapping
    map_update_interval: 1.0
    resolution: 0.05
    minimum_travel_distance: 0.0
    minimum_travel_heading: 0.0
YAML
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=/tmp/slam_live.yaml use_sim_time:=true > /tmp/nidar_slam.log 2>&1 &

echo "      Waiting for /map..."
for i in $(seq 1 30); do
  if ros2 topic list 2>/dev/null | grep -q "^/map$"; then
    echo "      /map is live!"
    break
  fi
  sleep 1
done

echo "[4/7] Starting non_wall_detector_node.py (so /non_wall_markers appears in RViz2)..."
python3 -u $SCRIPT_DIR/non_wall_detector_node.py --ros-args -p use_sim_time:=true -p map_topic:=/map -p cloud_topic:=/lidar_3d/cloud_complete > /tmp/nidar_detector.log 2>&1 &
sleep 2

echo "[5/7] Launching RViz2..."
if [ -f $SCRIPT_DIR/live_gazebo.rviz ]; then
  echo "      Loading saved config: $SCRIPT_DIR/live_gazebo.rviz"
  rviz2 -d $SCRIPT_DIR/live_gazebo.rviz --ros-args -p use_sim_time:=true > /tmp/nidar_rviz.log 2>&1 &
else
  rviz2 --ros-args -p use_sim_time:=true > /tmp/nidar_rviz.log 2>&1 &
fi
sleep 2

echo ""
echo "=================================================================="
echo " PAUSED FOR RVIZ2 SETUP — Drone is holding at spawn."
echo " 1. Set Fixed Frame -> map"
echo " 2. Add /map (Map -> Topic -> Durability Policy: Transient Local)"
echo " 3. Add /lidar_3d/cloud_complete (PointCloud2 -> Size: 0.04, Decay Time: 600)"
echo " 4. Add /non_wall_markers (MarkerArray)"
echo " 5. Save once: File -> Save Config As -> $SCRIPT_DIR/live_gazebo.rviz"
echo "=================================================================="
read -r -p "Press ENTER here once RViz2 is ready to start autonomous flight & scanning... "

echo "[6/7] Launching autonomous_explorer.py..."
python3 "$EXPLORER" --ros-args -p use_sim_time:=true > /tmp/nidar_explorer.log 2>&1 &
sleep 2

echo "[7/7] Launching auto_scan_trigger.py..."
python3 "$TRIGGER" --ros-args -p use_sim_time:=true > /tmp/nidar_trigger.log 2>&1 &

echo ""
echo "Autonomous exploration & 3D scanning ACTIVE! Showing detector logs (Ctrl+C stops everything):"
tail -n +1 -f /tmp/nidar_detector.log

#!/usr/bin/env bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export GZ_VERSION=harmonic
source /opt/ros/humble/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash
[ -f ~/drone_lidar_ws/install/local_setup.bash ] && source ~/drone_lidar_ws/install/local_setup.bash

[ ! -f $SCRIPT_DIR/small_test_arena.sdf ] && python3 $SCRIPT_DIR/build_small_arena.py

PKG_PREFIX=$(ros2 pkg prefix nidar_drone_description 2>/dev/null)
PKG_SHARE="$PKG_PREFIX/share/nidar_drone_description"
SIM_LAUNCH="$PKG_SHARE/launch/sim.launch.py"
ARENA_DST=$(realpath "$PKG_SHARE/worlds/maze_arena.sdf" 2>/dev/null)
EXPLORER=$(find ~/ros2_ws ~/drone_lidar_ws -name "autonomous_explorer.py" 2>/dev/null | head -n 1)
TRIGGER=$(find ~/ros2_ws ~/drone_lidar_ws -name "auto_scan_trigger.py" 2>/dev/null | head -n 1)
BACKUP_FILE="/tmp/maze_arena_orig_backup.sdf"

if [ ! -f "$SIM_LAUNCH" ] || [ ! -f "$ARENA_DST" ] || [ -z "$EXPLORER" ] || [ -z "$TRIGGER" ]; then
  echo "ERROR: Missing file -> SIM_LAUNCH='$SIM_LAUNCH' ARENA_DST='$ARENA_DST' EXPLORER='$EXPLORER' TRIGGER='$TRIGGER'"
  exit 1
fi

cleanup() {
  echo ""
  echo "Stopping processes and restoring full NIDAR maze_arena.sdf..."
  pkill -9 -f "gz sim|rviz2|slam_toolbox|non_wall_detector|autonomous_explorer|auto_scan_trigger|ros_gz|dual_mode_lidar|robot_state_publisher" 2>/dev/null || true
  if [ -f "$BACKUP_FILE" ]; then
    cp "$BACKUP_FILE" "$ARENA_DST"
    rm -f "$BACKUP_FILE"
    echo "Restored original $ARENA_DST"
  fi
  exit 0
}
trap cleanup EXIT INT TERM

echo "[1/7] Cleaning old processes & swapping runtime arena..."
pkill -9 -f "gz sim|rviz2|slam_toolbox|non_wall_detector|autonomous_explorer|auto_scan_trigger|ros_gz|dual_mode_lidar|robot_state_publisher" 2>/dev/null || true
sleep 1

if [ ! -f "$BACKUP_FILE" ]; then
  if grep -q "survivor_wallhug" "$ARENA_DST"; then
    ORIG_SRC=$(find ~/drone_lidar_ws/src ~/ros2_ws/src -name "maze_arena.sdf" 2>/dev/null | head -n 1)
    [ -n "$ORIG_SRC" ] && cp "$ORIG_SRC" "$BACKUP_FILE"
  else
    cp "$ARENA_DST" "$BACKUP_FILE"
  fi
fi
cp $SCRIPT_DIR/small_test_arena.sdf "$ARENA_DST"

echo "[2/7] Launching Gazebo ($SIM_LAUNCH)..."
ros2 launch "$SIM_LAUNCH" > /tmp/nidar_gazebo.log 2>&1 &
SCAN_OK=0
for i in $(seq 1 40); do
  if ros2 topic list 2>/dev/null | grep -q "^/scan_2d$"; then
    SCAN_OK=1
    echo "      /scan_2d is live!"
    break
  fi
  sleep 1
done

if [ "$SCAN_OK" -ne 1 ]; then
  echo "ERROR: Gazebo did not publish /scan_2d. First 30 lines of /tmp/nidar_gazebo.log:"
  head -n 30 /tmp/nidar_gazebo.log
  exit 1
fi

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
for i in $(seq 1 30); do
  ros2 topic list 2>/dev/null | grep -q "^/map$" && break
  sleep 1
done

echo "[4/7] Starting non_wall_detector_node.py..."
python3 -u $SCRIPT_DIR/non_wall_detector_node.py --ros-args -p use_sim_time:=true -p map_topic:=/map -p cloud_topic:=/lidar_3d/cloud_complete > /tmp/nidar_detector.log 2>&1 &
sleep 2

echo "[5/7] Launching pre-configured RViz2 ($SCRIPT_DIR/small_arena.rviz)..."
rviz2 -d $SCRIPT_DIR/small_arena.rviz --ros-args -p use_sim_time:=true > /tmp/nidar_rviz.log 2>&1 &
sleep 2

echo ""
echo "=================================================================="
echo " READY: Gazebo shows the 2-room arena and RViz2 is pre-configured."
echo " Press ENTER to start autonomous flight & hemisphere scanning..."
echo "=================================================================="
read -r -p "Press ENTER to start... "

echo "[6/7] Launching autonomous_explorer.py..."
python3 "$EXPLORER" --ros-args -p use_sim_time:=true > /tmp/nidar_explorer.log 2>&1 &
sleep 2

echo "[7/7] Launching auto_scan_trigger.py..."
python3 "$TRIGGER" --ros-args -p use_sim_time:=true > /tmp/nidar_trigger.log 2>&1 &

echo ""
echo "Running! Live detector logs below (Ctrl+C stops & restores full NIDAR maze):"
tail -n +1 -f /tmp/nidar_detector.log

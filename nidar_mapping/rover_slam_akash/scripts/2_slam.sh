#!/bin/bash
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
LOG=/tmp/nidar_logs; mkdir -p $LOG
cleanup() { kill $(jobs -p) 2>/dev/null; pkill -f async_slam_toolbox_node 2>/dev/null; }
trap cleanup EXIT
trap 'exit 0' INT TERM
fail() { echo ""; echo "FAIL at stage: $1"; echo "--- last log lines ---"; tail -n 15 "$2" 2>/dev/null; exit 1; }
have() { timeout "$2" ros2 topic echo "$1" --once --qos-reliability best_effort >/dev/null 2>&1; }

echo "[1/5] Checking Gazebo is running..."
for i in $(seq 1 20); do gz topic -l 2>/dev/null | grep -qx "/scan" && break; sleep 1; done
gz topic -l 2>/dev/null | grep -qx "/scan" || fail "Gazebo is not publishing /scan. Start script 1 first and press the play button." /dev/null
echo "      OK"

echo "[2/5] Starting ROS-Gazebo bridge..."
ros2 run ros_gz_bridge parameter_bridge \
 '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock' \
 '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan' \
 '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry' \
 '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V' \
 '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist' > $LOG/bridge.log 2>&1 &
sleep 4
for t in /clock /scan /odom /tf; do
  have $t 10 || fail "bridge: no data on $t (Gazebo paused, or bridge not built for Harmonic)" $LOG/bridge.log
done
echo "      OK (/clock /scan /odom /tf all flowing)"

echo "[3/5] Starting LiDAR transform (base_link -> lidar_link)..."
ros2 run tf2_ros static_transform_publisher --x 0.1 --y 0 --z 0.12 --frame-id base_link --child-frame-id lidar_link > $LOG/tf.log 2>&1 &
sleep 2
timeout 8 ros2 topic echo /tf_static --once --qos-durability transient_local --qos-reliability reliable >/dev/null 2>&1 || fail "static transform not published" $LOG/tf.log
echo "      OK"

echo "[4/5] Starting slam_toolbox..."
[ -f "$ROOT/config/slam_params.yaml" ] || fail "slam_params.yaml not found at $ROOT/config" /dev/null
ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$ROOT/config/slam_params.yaml" use_sim_time:=true > $LOG/slam.log 2>&1 &
sleep 8
pgrep -f async_slam_toolbox_node >/dev/null || fail "slam_toolbox crashed on start" $LOG/slam.log
N=$(grep -c "Failed to compute odom pose" $LOG/slam.log)
[ "$N" -gt 3 ] && fail "slam_toolbox cannot see odom->base_link transform ($N warnings)" $LOG/slam.log
echo "      OK (running)"

echo "[5/5] Waiting for the first map..."
timeout 30 ros2 topic echo /map --once --qos-durability transient_local --qos-reliability reliable --field info >/dev/null 2>&1 || fail "SLAM is running but publishing no /map" $LOG/slam.log
echo "      OK"
echo ""
echo "=========== ALL 5 STAGES PASSED. Start RViz and the rover now. ==========="
echo "(Leave this terminal open. Ctrl+C stops everything.)"
tail -f $LOG/slam.log

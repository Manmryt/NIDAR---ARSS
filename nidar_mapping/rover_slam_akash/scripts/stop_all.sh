#!/bin/bash
pkill -9 -f "gz sim"; pkill -9 -f parameter_bridge; pkill -9 -f static_transform_publisher
pkill -9 -f slam_toolbox; pkill -9 -f rviz2; pkill -9 -f teleop_twist; pkill -9 -f auto_explore
source /opt/ros/humble/setup.bash
ros2 daemon stop
echo "all stopped"

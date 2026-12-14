# Rover SLAM test (Akash)

Ground rover with a 2D LiDAR in a grid arena (13 x 9 m, 6 rooms, 6 survivors, 2 obstacles).
slam_toolbox builds the map while the rover explores autonomously by following walls.
Purpose: get a clear map on the rover first, then move the same LiDAR SLAM to the drone.

## Status
- Working: Gazebo arena, rover, LiDAR bridge, slam_toolbox, autonomous wall-following, map saving.
- Not good enough yet: the saved map in maps/ has smeared and doubled walls and a fan-shaped corridor.
  Suspected causes: scan-matching drift in the long straight corridor, and wheel slip during turns.
- Next: tune slam_toolbox, slow the rover down, then test with noisy odometry and with no odometry (the drone will have none).

## Needs
ROS 2 Humble, Gazebo Harmonic, ros_gz_bridge built for Harmonic (in ~/ros2_ws), slam_toolbox, nav2_map_server, rviz2.

## Run
scripts/start_all.sh     starts Gazebo, SLAM, RViz and the autonomous rover
scripts/5_save_map.sh    saves the map into maps/ when the rover window prints DONE
scripts/stop_all.sh      stops everything
Manual order: 1_gazebo.sh, 2_slam.sh, 4_rviz.sh, 3_auto.sh (3_teleop.sh for keyboard driving)

## Coordinates
Arena origin is the bottom-left corner (0,0). x along 13 m, y along 9 m. Rover starts at (0.8, 4.5).
SLAM map origin is the rover start: arena_x = map_x + 0.8, arena_y = map_y + 4.5.
Arena size and cell size are set at the top of arena/make_slam_arena.py.

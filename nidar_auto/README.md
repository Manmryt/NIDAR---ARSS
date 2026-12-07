# nidar_auto: autonomous maze mapping + thermal detection (ROS 2 + Gazebo Harmonic + ArduPilot DDS)

Build:   cd ~/ros2_ws/src && cp -r nidar_auto . && cd .. && colcon build --packages-select nidar_auto && source install/setup.bash
Run:     ros2 launch nidar_auto bringup.launch.py  [sim_launch:=/path/to/your_arena_launch.py output_dir:=~/nidar_out]
Outputs: map.pgm, map.yaml, map.png (with markers), detections.json in output_dir.

Setup you must do once:
1. sdf/sensors_snippets.sdf: add sensors system to the world, 2D lidar + thermal camera to the Iris, thermal plugin to survivors (340 K) and obstacles (270 K).
2. sim_launch must start Gazebo with your arena + Iris and ArduPilot SITL with DDS enabled (/ap/* topics).
   Make sure only ONE node publishes /tf odom->base_link (pose_tf does it; disable any other source).
3. Check logs: thermal_detector prints min/max K every 5 s. Adjust kelvin_per_count and the human/object bands to match.

Topics: /scan, /thermal/image, /thermal/detections (JSON), /map, /detections_markers, /explore/*, /ap/*.
Tuning: frontier_explorer (max_speed, inflate 0.35, stop_dist 0.4), mission_manager (alt, explore_timeout, batt_return).
Limits: thermal camera is forward-facing only; the drone yaws to its travel direction, so side rooms are seen when entered.

Low-RAM defaults (8 GB laptops): lidar 360 samples, thermal 160x120 @ 5 Hz, RViz off by default (add rviz:=true to open it).

Stock bringup notes: topics are /ap/v1/* (param ap_prefix on mission_manager), /scan and /tf (odom->base_link) come from ardupilot_gz_bringup with use_gz_tf:=true, so pose_tf is not launched.
Lidar: edit ardupilot_gz_description/models/lidar_3d/model.sdf to 1 vertical sample, min range 0.15.

Sim setup (stock iris_maze): python3 tools/setup_sim.py --survivor X Y ... --obstacle X Y ...  then rebuild ardupilot_gz_description and ardupilot_gz_gazebo.
Thermal sensor type is "thermal", 16-bit, temperature = pixel * 0.01 K. Survivors 340 K, obstacles 270 K, ambient about 288 K.

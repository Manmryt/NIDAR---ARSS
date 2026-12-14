import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    world = os.path.join(share('nidar_drone_description'), 'worlds', 'maze_arena.sdf')
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-v4 -r {world}'}.items())
    iris = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('ardupilot_gz_bringup'), 'launch', 'iris_maze.launch.py')),
        launch_arguments={
            'use_gz_sim_server': 'false', 'use_gz_sim_gui': 'false',
            'world_name': 'maze_arena', 'use_gz_tf': 'true',
            'x': '4.73', 'y': '-8.25', 'z': '0.25', 'Y': '1.5708',
            'defaults': '/home/drone/ros2_ws/install/ardupilot_sitl/share/ardupilot_sitl/config/default_params/copter.parm,/home/drone/ros2_ws/install/ardupilot_sitl/share/ardupilot_sitl/config/default_params/gazebo-iris.parm,/home/drone/ros2_ws/install/ardupilot_sitl/share/ardupilot_sitl/config/default_params/dds_udp.parm,/home/drone/ros2_ws/install/ardupilot_sitl/share/ardupilot_sitl/config/default_params/dds_use_ns.parm,/home/drone/drone_lidar_ws/gps_denied.parm',
            'rviz': 'false'
        }.items())
    return LaunchDescription([DeclareLaunchArgument('rviz', default_value='false'), gz, iris])

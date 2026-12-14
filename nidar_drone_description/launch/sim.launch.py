import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command
from launch_ros.actions import Node

def generate_launch_description():
    pkg = get_package_share_directory('nidar_drone_description')
    urdf = os.path.join(pkg, 'urdf', 'drone_rplidar.urdf.xacro')
    world = os.path.join(pkg, 'worlds', 'maze_arena.sdf')
    bridge = os.path.join(pkg, 'config', 'bridge.yaml')
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world}'}.items())
    return LaunchDescription([
        gz,
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': Command(['xacro ', urdf]), 'use_sim_time': True}]),
        Node(package='ros_gz_sim', executable='create', output='screen',
             arguments=['-name', 'drone_rplidar', '-topic', 'robot_description', '-x', '4.73', '-y', '-8.25', '-z', '1.2', '-Y', '1.5708', '-Y', '1.5708', '-Y', '1.5708']),
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': bridge, 'use_sim_time': True}]),
        Node(package='nidar_mapping', executable='dual_mode_lidar_node', output='screen',
             parameters=[{'use_sim_time': True}]),
    ])

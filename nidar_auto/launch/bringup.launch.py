import os
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    me = share('nidar_auto')
    sim_default = os.path.join(share('ardupilot_gz_bringup'), 'launch', 'iris_maze.launch.py')
    sim_arg = DeclareLaunchArgument('sim_launch', default_value=sim_default,
                                    description='Launch file that starts Gazebo(+arena) and ArduPilot SITL with DDS')
    out_arg = DeclareLaunchArgument('output_dir', default_value='~/nidar_out')
    rviz_arg = DeclareLaunchArgument('rviz', default_value='false', description='open RViz (uses ~0.5-1 GB RAM)')
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(LaunchConfiguration('sim_launch')),
                                   launch_arguments={'rviz': LaunchConfiguration('rviz'), 'use_gz_tf': 'true'}.items())
    sim_time = {'use_sim_time': True}
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  parameters=[{'config_file': os.path.join(me, 'config', 'bridge.yaml')}, sim_time])
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share('slam_toolbox'), 'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': os.path.join(me, 'config', 'slam.yaml'),
                          'use_sim_time': 'true'}.items())
    out = {'output_dir': LaunchConfiguration('output_dir')}
    nodes = [Node(package='nidar_auto', executable=e, output='screen', parameters=[sim_time, *extra])
             for e, extra in (('thermal_detector', []), ('detection_localizer', [out]),
                              ('frontier_explorer', []), ('mission_manager', [out]))]
    rviz = Node(package='rviz2', executable='rviz2', parameters=[sim_time], condition=IfCondition(LaunchConfiguration('rviz')))
    return LaunchDescription([sim_arg, out_arg, rviz_arg, sim, bridge, pose_after(slam), *nodes, rviz])


def pose_after(x):
    return TimerAction(period=5.0, actions=[x])

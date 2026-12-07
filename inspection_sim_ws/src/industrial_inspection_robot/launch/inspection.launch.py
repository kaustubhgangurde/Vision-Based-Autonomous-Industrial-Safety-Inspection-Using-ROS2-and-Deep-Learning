import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('industrial_inspection_robot')
    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'mapping.launch.py'))
    )
    points = os.path.join(share, 'config', 'inspection_points.yaml')
    detector = Node(
        package='industrial_inspection_robot', executable='hazard_detector',
        output='screen', parameters=[{'use_sim_time': True}]
    )
    monitor = Node(
        package='industrial_inspection_robot', executable='system_monitor',
        output='screen', parameters=[{'use_sim_time': True}]
    )
    reporter = Node(
        package='industrial_inspection_robot', executable='report_writer',
        output='screen', parameters=[{'use_sim_time': True}]
    )
    mission = Node(
        package='industrial_inspection_robot', executable='inspection_manager',
        output='screen',
        parameters=[{'use_sim_time': True, 'waypoints_file': points,
                     'goal_timeout_sec': 240.0, 'dwell_sec': 3.0}]
    )
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        mapping, detector, monitor, reporter,
        TimerAction(period=15.0, actions=[mission]),
    ])

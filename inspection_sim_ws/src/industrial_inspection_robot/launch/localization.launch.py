import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('industrial_inspection_robot')
    nav2_share = get_package_share_directory('nav2_bringup')
    params = os.path.join(share, 'config', 'nav2.yaml')
    rviz_config = os.path.join(share, 'rviz', 'inspection.rviz')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sim.launch.py'))
    )
    localization = TimerAction(period=6.0, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'localization_launch.py')),
            launch_arguments={'map': LaunchConfiguration('map'),
                              'use_sim_time': 'true', 'params_file': params}.items()
        )
    ])
    navigation = TimerAction(period=10.0, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'navigation_launch.py')),
            launch_arguments={'use_sim_time': 'true', 'params_file': params}.items()
        )
    ])
    rviz = Node(package='rviz2', executable='rviz2',
                arguments=['-d', rviz_config], parameters=[{'use_sim_time': True}], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to saved Nav2 map YAML'),
        sim, localization, navigation, rviz
    ])

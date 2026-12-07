import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('industrial_inspection_robot')
    gz_share = get_package_share_directory('ros_gz_sim')
    world = os.path.join(share, 'worlds', 'industrial_plant.sdf')
    xacro_file = os.path.join(share, 'description', 'inspection_rover.urdf.xacro')
    ekf_params = os.path.join(share, 'config', 'ekf.yaml')

    import xacro
    robot_description = xacro.process_file(xacro_file).toxml()

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_share, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r -v 3 ' + world}.items()
    )
    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        name='robot_state_publisher', output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}]
    )
    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', '/robot_description', '-name', 'inspection_rover',
                   '-x', '0.0', '-y', '0.0', '-z', '0.18'],
        output='screen'
    )
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
            '/wheel/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            '/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
            '/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/camera/depth_image@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            '/imu/data@sensor_msgs/msg/Imu[ignition.msgs.IMU',
            '/joint_states@sensor_msgs/msg/JointState[ignition.msgs.Model',
        ],
    )
    ekf = Node(
        package='robot_localization', executable='ekf_node',
        name='ekf_filter_node', output='screen',
        parameters=[ekf_params, {'use_sim_time': True}]
    )

    return LaunchDescription([
        gazebo, rsp, bridge, ekf,
        TimerAction(period=3.0, actions=[spawn]),
    ])

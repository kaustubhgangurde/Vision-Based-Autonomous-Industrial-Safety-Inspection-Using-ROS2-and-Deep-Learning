from glob import glob
from setuptools import setup

package_name = 'industrial_inspection_robot'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*')),
        ('share/' + package_name + '/description', glob('description/*')),
        ('share/' + package_name + '/worlds', glob('worlds/*')),
        ('share/' + package_name + '/rviz', glob('rviz/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Project Maintainer',
    maintainer_email='maintainer@example.com',
    description='Industrial inspection simulation for ROS 2 Humble.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'hazard_detector = industrial_inspection_robot.hazard_detector:main',
        'inspection_manager = industrial_inspection_robot.mission_manager:main',
        'system_monitor = industrial_inspection_robot.system_monitor:main',
        'report_writer = industrial_inspection_robot.report_writer:main',
    ]},
)

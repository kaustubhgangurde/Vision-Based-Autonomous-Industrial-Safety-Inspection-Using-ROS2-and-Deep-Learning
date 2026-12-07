# Industrial Inspection Simulation (ROS 2 Humble)

A separate simulation workspace derived from the original project. The original main branch and system ROS installation are not modified by this workspace.

## Safety and compatibility

This project targets Ubuntu 22.04 + the ROS 2 Humble installation you already have, using Gazebo Fortress packages where available.

**No ROS distribution reinstall is required. Do not run apt upgrade, purge, autoremove or package-removal commands for this project.** The helper named install_humble.sh is now a read-only dependency checker. It does not use sudo or apt.

## Included design

- Differential-drive inspection rover with 2D GPU LiDAR, RGB-D camera and simulated IMU.
- Wheel odometry + IMU yaw-rate fusion through robot_localization; the EKF owns odom -> base_footprint.
- Industrial-plant Gazebo world with walls, racks, machinery and colored inspection candidates.
- Separate launch files for simulation, online mapping, saved-map localization and inspection missions.
- SLAM Toolbox for occupancy mapping; Nav2 for planning/control; the mission executive sends NavigateToPose actions and does not publish a competing /cmd_vel.
- RGB-D color-candidate perception: camera intrinsics + measured depth + TF are required for map-frame coordinates. Missing depth or TF means no metric coordinate is emitted.
- Environment telemetry: fused pose, rolling robot path, obstacle sectors, sensor freshness, map coverage and simulated battery estimate.
- JSON and HTML inspection reports.
- Geometry unit tests and a workspace validation script.

## Check your existing installation (read-only)

From this folder:

~~~bash
bash scripts/install_humble.sh
~~~

This only checks for existing ROS packages and Python modules. It prints FOUND/MISSING lines. It does not install anything.

Do not install a second ROS distribution. If a dependency is missing, share the checker output first. We will determine whether it can be disabled or use something already installed before changing system packages.

## Build using what is already installed

~~~bash
source /opt/ros/humble/setup.bash
cd ~/inspection-simulation/inspection_sim_ws
bash scripts/validate_workspace.sh
~~~

The validation script performs syntax/Xacro checks, checks dependencies without installing them, then builds and tests inside this workspace. It does not run apt or rosdep.

If the build step reports a missing ROS package, stop and share the error. Do not run rosdep install automatically.

## Launch

After a successful build:

~~~bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch industrial_inspection_robot inspection.launch.py
~~~

## Mapping and map saving

~~~bash
ros2 launch industrial_inspection_robot mapping.launch.py
~~~

In another terminal:

~~~bash
source /opt/ros/humble/setup.bash
source ~/inspection-simulation/inspection_sim_ws/install/setup.bash
mkdir -p ~/inspection_maps
ros2 run nav2_map_server map_saver_cli -f ~/inspection_maps/industrial_hall
~~~

## Saved-map localization

~~~bash
ros2 launch industrial_inspection_robot localization.launch.py map:=/home/$USER/inspection_maps/industrial_hall.yaml
~~~

## Main ROS topics

- Simulation and motion: /clock, /cmd_vel, /wheel/odometry, /odometry/filtered, /imu/data, /joint_states.
- Sensors and mapping: /scan, /camera/image, /camera/depth_image, /camera/camera_info, /map, /tf.
- Inspection: /inspection/status, /inspection/detected_hazards, /inspection/hazard_image, /inspection/hazard_markers.
- Environment and health: /inspection/battery, /inspection/telemetry, /inspection/path, /diagnostics.

## Important limitations

- Battery percentage is a simulation estimate, not physical battery telemetry.
- HSV detections are color candidates, not certified hazard classifications and not a trained YOLO model.
- Map-frame candidate positions require valid CameraInfo, depth and TF.
- Gazebo simulation is not evidence of industrial safety certification or real-robot performance.
- Runtime execution still has to be verified on your machine.

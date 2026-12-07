# Industrial Inspection Simulation (ROS 2 Humble)

A new, separate simulation workspace added alongside the original project. The existing `main` branch is unchanged.

## Target platform

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Fortress via `ros_gz`
- Nav2, SLAM Toolbox, robot_localization and RViz2

Humble's standard binary pairing is Gazebo Fortress. The world and model use Fortress / Ignition plugin and bridge naming; do not substitute Garden/Harmonic plugin names without porting the simulation.

## What is included

- Differential-drive inspection rover with 2D GPU LiDAR, RGB-D camera and simulated IMU.
- Wheel odometry + IMU yaw-rate fusion through `robot_localization`; the EKF owns `odom -> base_footprint`.
- Industrial-plant Gazebo world with walls, racks, machinery and colored inspection candidates.
- Separate launch files for simulation, online mapping, saved-map localization and inspection missions.
- SLAM Toolbox for occupancy mapping; Nav2 for planning/control; the mission executive sends `NavigateToPose` actions and does not publish a competing `/cmd_vel`.
- RGB-D color-candidate perception: camera intrinsics + measured depth + TF are required for map-frame coordinates. Missing depth or TF means no metric coordinate is emitted.
- Environment telemetry: fused pose, rolling robot path, obstacle sectors, sensor freshness, map coverage and simulated battery estimate.
- JSON and HTML inspection reports.
- Geometry unit tests and a workspace validation script.

## Clone and build

Run on the Ubuntu 22.04 machine with ROS 2 Humble installed:

~~~bash
git clone --branch ai-simulation-redesign --single-branch \
  https://github.com/kaustubhgangurde/Vision-Based-Autonomous-Industrial-Safety-Inspection-Using-ROS2-and-Deep-Learning.git \
  ~/inspection-simulation

cd ~/inspection-simulation/inspection_sim_ws
bash scripts/install_humble.sh
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
~~~

For XML/YAML/Xacro, build and package-test checks:

~~~bash
bash scripts/validate_workspace.sh
~~~

## Launch the full inspection simulation

~~~bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch industrial_inspection_robot inspection.launch.py
~~~

This starts Gazebo, the ROS-Gazebo bridge, robot_state_publisher, EKF, SLAM Toolbox, Nav2, RViz, perception, telemetry, report writer and the waypoint mission manager.

## Mapping and map saving

To run mapping without the inspection mission:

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
ros2 launch industrial_inspection_robot localization.launch.py \
  map:=/home/$USER/inspection_maps/industrial_hall.yaml
~~~

## Main ROS topics

- Simulation and motion: `/clock`, `/cmd_vel`, `/wheel/odometry`, `/odometry/filtered`, `/imu/data`, `/joint_states`.
- Sensors and mapping: `/scan`, `/camera/image`, `/camera/depth_image`, `/camera/camera_info`, `/map`, `/tf`.
- Inspection: `/inspection/status`, `/inspection/detected_hazards`, `/inspection/hazard_image`, `/inspection/hazard_markers`.
- Environment and health: `/inspection/battery`, `/inspection/telemetry`, `/inspection/path`, `/diagnostics`.

## Runtime checks

~~~bash
ros2 topic hz /scan
ros2 topic hz /odometry/filtered
ros2 topic hz /imu/data
ros2 topic echo /inspection/telemetry --once
ros2 topic echo /inspection/path --once
ros2 run tf2_tools view_frames
ros2 lifecycle nodes
ros2 action list
~~~

Expected transform ownership: Gazebo publishes wheel odometry; robot_localization fuses wheel odometry and IMU and publishes `odom -> base_footprint`; robot_state_publisher publishes the robot's fixed/joint transforms; SLAM Toolbox publishes `map -> odom`.

## Important limitations

- Battery percentage is a simulation estimate, not physical battery telemetry.
- HSV detections are color candidates, not certified hazard classifications and not a trained YOLO model.
- Map-frame candidate positions require valid CameraInfo, depth and TF.
- Gazebo simulation is not evidence of industrial safety certification or real-robot performance.
- The workspace has been added to the GitHub branch, but it still needs to be built and run on the target Ubuntu machine. Runtime success is not claimed until those checks pass.

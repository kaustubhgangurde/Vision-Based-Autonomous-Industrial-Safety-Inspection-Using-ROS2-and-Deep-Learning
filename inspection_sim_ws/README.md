# Industrial Inspection Simulation (ROS 2 Humble)

A separate simulation workspace derived from the original project. The original package and main branch remain unchanged.

## Target platform
- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Fortress via ros_gz
- Nav2, SLAM Toolbox and RViz2

## Included design
- Differential-drive rover with 2D GPU LiDAR and RGB-D camera.
- Industrial plant SDF world with racks, machinery and colored inspection candidates.
- Separate simulation, online mapping, saved-map localization and mission launches.
- Nav2 owns motion planning; the mission executive sends NavigateToPose actions and never competes by publishing cmd_vel.
- RGB-D candidate perception deprojects image pixels using camera intrinsics and depth, then transforms points into map. Missing depth or TF means no world coordinate is published.
- Simulated battery, pose, obstacle-sector and sensor-freshness telemetry; rolling `/inspection/path` trajectory; map explored-area statistics (known/free/occupied/unknown cells).
- JSON/HTML inspection reports and pure geometry unit tests.

## Install
Clone the branch and enter the workspace:

~~~bash
git clone --branch ai-simulation-redesign https://github.com/kaustubhgangurde/Vision-Based-Autonomous-Industrial-Safety-Inspection-Using-ROS2-and-Deep-Learning.git
cd Vision-Based-Autonomous-Industrial-Safety-Inspection-Using-ROS2-and-Deep-Learning/inspection_sim_ws
bash scripts/install_humble.sh
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
~~~

## Full simulation
~~~bash
ros2 launch industrial_inspection_robot inspection.launch.py
~~~

This starts Gazebo, SLAM Toolbox, Nav2, RViz, RGB-D candidate detection, mission management and telemetry.

## Mapping and map save
~~~bash
ros2 launch industrial_inspection_robot mapping.launch.py
mkdir -p ~/inspection_maps
ros2 run nav2_map_server map_saver_cli -f ~/inspection_maps/industrial_hall
~~~

## Saved-map localization
~~~bash
ros2 launch industrial_inspection_robot localization.launch.py map:=/home/$USER/inspection_maps/industrial_hall.yaml
~~~

## Useful topics
- /clock, /cmd_vel, /odom, /scan
- /camera/depth_image, /camera/camera_info
- /map, /tf, /inspection/status
- /inspection/detected_hazards, /inspection/hazard_image, /inspection/hazard_markers
- /inspection/battery, /inspection/telemetry, `/inspection/path`, /diagnostics

## Validation
Run pure tests:
~~~bash
colcon test --packages-select industrial_inspection_robot
colcon test-result --verbose
~~~

Runtime checks on the target machine:
~~~bash
ros2 topic hz /clock
ros2 topic hz /scan
ros2 topic hz /odom
ros2 topic hz /camera/image\nros2 topic hz /camera/depth_image\nros2 topic echo /inspection/telemetry --once\nros2 topic echo /inspection/path --once
ros2 run tf2_tools view_frames
ros2 lifecycle nodes
ros2 action list
~~~

Verify that map -> odom -> base_footprint -> base_link exists, Nav2 lifecycle nodes activate, the mission reaches checkpoints, and map save/reload works.

## Limits
- Battery percentage is simulated, not hardware feedback.
- HSV detections are color candidates, not verified hazard diagnoses.
- Metric candidate positions require valid camera calibration, depth and TF.
- Gazebo does not prove industrial safety certification or real-robot performance.
- The runtime simulation still requires execution on the user's Ubuntu machine; this README does not claim that has already passed.

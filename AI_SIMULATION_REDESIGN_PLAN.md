# AI Simulation Redesign Plan

## Goal
Create a separate, reproducible ROS 2 Humble + Gazebo Fortress simulation workspace based on the original industrial safety inspection project, without changing the original `main` branch.

## Baseline inspected
The existing repository includes:
- A Gazebo SDF industrial world with racks, machinery, fire barrel, chemical spill and pathway blockage.
- A differential-drive robot Xacro with 2D GPU LiDAR and RGB camera.
- SLAM Toolbox parameters, a partial Nav2 parameter file, launch files, inspection waypoint controller, HSV detector with optional YOLO import, telemetry and HTML/JSON report generation.

## Verified baseline defects
1. Package build metadata is internally inconsistent: CMake installs standalone Python scripts in an ament_cmake package, but the CMake dependency list includes rclcpp while runtime scripts use rclpy; key runtime dependencies (robot_state_publisher, joint_state_publisher, rviz2, cv_bridge, visualization_msgs, slam_toolbox, nav2_bringup, Python OpenCV/NumPy) are incomplete or inconsistently declared.
2. The Nav2 parameter file is only a fragment: it lacks controller plugins, costmap layers/observation sources, planner and behavior server configuration.
3. navigation.launch.py starts SLAM and a custom direct-Twist waypoint manager but does not launch Nav2's controller/planner/action servers. The manager is not sending NavigateToPose actions; it directly writes /cmd_vel.
4. sim.launch.py bridges /odom with Gazebo-to-ROS direction incorrectly for a Gazebo publisher, and joint-state bridge typing is questionable. TF ownership is not clearly defined.
5. Camera and LiDAR frame/topic conventions are not validated end-to-end.
6. Hazard detector imports YOLO but never invokes inference. HSV blobs are assigned an arbitrary synthetic confidence. World coordinates are fabricated by projecting a guessed constant depth along robot heading; camera pixel geometry, CameraInfo, depth data, timestamps and TF transforms are not used. Markers use odom frame instead of a stable map frame.
7. Scan handling assumes the middle array index is forward instead of using angle_min/angle_increment, and stale scan data can appear safe.
8. Report generator uses absolute paths, inconsistent output directories, broad exception swallowing, and attempts to open a report path that may not be the output path.
9. run_demo.sh hard-codes a workspace path, deletes build/install/log on every run, does not source dependencies robustly, and can delete user build artifacts unnecessarily.
10. README claims broad ROS/Gazebo compatibility without distro-specific dependency instructions.

## Compatibility target
Default to Ubuntu 22.04 + ROS 2 Humble + Gazebo Fortress using ROS binary packages. Do not assume Gazebo Harmonic is the stock Humble pairing; Harmonic requires a non-standard OSRF package route and should be an explicitly documented alternate profile.

## Proposed new architecture
- Separate ROS 2 workspace: `inspection_sim_ws`.
- Robot description: Xacro with base_footprint -> base_link, physically plausible inertias, differential drive, 2D LiDAR, RGB camera and CameraInfo; keep simulation and frame conventions explicit.
- Gazebo world: deterministic industrial plant with labeled hazards, obstacles, walls, lanes and inspection checkpoints.
- ROS-Gazebo bridges: explicitly direction-correct /clock, /cmd_vel, /odom, /scan, /camera/image_raw, /camera/camera_info and joint states; one TF authority per transform.
- Mapping: slam_toolbox online async mapping while teleoperating / autonomous exploration; provide map save flow and a separate localization launch loading saved map.
- Navigation: use Nav2 bringup with a complete Humble parameter set, obstacle/inflation layers, AMCL localization for saved maps, and a mission executive using NavigateToPose action (never competing direct /cmd_vel).
- Inspection mission: checkpoint configuration via YAML, mission state/health telemetry, pause/resume/abort and return-to-dock simulated state; no claim of physical charging unless modeled.
- Perception: deterministic simulation-ground-truth hazard labels for repeatable evaluation; separate visual detector interface. Do not publish world coordinates or confidence unless derived from calibrated camera geometry/depth and a valid TF transform. YOLO integration must actually call inference and must be optional with explicit model path/config.
- Environment tracking: publish robot pose, mission progress, battery simulation state (clearly identified as simulated), system health, sensor freshness and hazard inventory.
- Reporting: configurable output directory, JSON + HTML, mission id/time, hazards with coordinate frame and provenance, route coverage, sensor freshness, map metadata and software versions.
- Validation: lint/XML/YAML checks, URDF/Xacro processing, launch graph tests, unit tests for angle-aware LiDAR sectors, coordinate projection and report schema; runtime checklist for /clock, /tf, /odom, /scan, image, map, Nav2 lifecycle, action completion and saved map reload.

## Acceptance criteria
1. Clean dependency installation succeeds on the target Ubuntu/ROS/Gazebo combination.
2. `colcon build --symlink-install` succeeds from the new workspace.
3. One documented launch starts Gazebo, robot, bridges and RViz without missing package/plugin errors.
4. /clock advances; /scan, /odom, camera image and camera info publish with non-zero rates; TF tree has no competing publishers.
5. SLAM builds a map and map saver writes it; a second launch can localize on the saved map.
6. Nav2 lifecycle nodes become active and NavigateToPose reaches multiple checkpoints without a competing velocity publisher.
7. Hazard locations are either explicit simulator ground truth or computed using calibrated projection + TF; unknown locations stay unknown.
8. Inspection telemetry and report files are generated and schema-validated.
9. Tests are runnable and results are documented; do not label simulation "fully executable" until these criteria are tested on the target machine.

## Non-goals / honesty
- Gazebo simulation cannot prove industrial functional safety certification.
- A simulated battery percentage is not an electrical battery model.
- RGB-only images do not yield metric world coordinates without depth, stereo, known object geometry, or another explicit range source.
- No real-world hazard classifier accuracy claims without a labeled dataset and evaluation.

#!/usr/bin/env bash
set -euo pipefail

if ! grep -q 'VERSION_ID="22.04"' /etc/os-release; then
  echo "This script targets Ubuntu 22.04." >&2
  exit 1
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "Install ROS 2 Humble Desktop first: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html" >&2
  exit 1
fi

sudo apt update
sudo apt install -y \
  ros-humble-ros-gz ros-humble-nav2-bringup ros-humble-slam-toolbox \
  ros-humble-robot-localization \
  ros-humble-xacro ros-humble-robot-state-publisher ros-humble-rviz2 \
  ros-humble-cv-bridge ros-humble-image-transport ros-humble-tf2-ros \
  ros-humble-tf2-geometry-msgs ros-humble-message-filters \
  ros-humble-diagnostic-msgs ros-humble-nav2-msgs \
  python3-opencv python3-yaml python3-colcon-common-extensions python3-rosdep

echo "Install complete. Source /opt/ros/humble/setup.bash, then run rosdep and colcon."

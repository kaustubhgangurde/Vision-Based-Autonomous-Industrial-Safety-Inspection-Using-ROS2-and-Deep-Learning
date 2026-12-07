#!/usr/bin/env bash
# READ-ONLY checker. No apt, rosdep, sudo, purge or autoremove commands.
# Do not enable nounset: ROS setup scripts may read intentionally unset variables.
set -eo pipefail

echo "Read-only ROS 2 environment check. No packages will be installed or removed."

if [[ -f /etc/os-release ]]; then
  . /etc/os-release
  echo "OS: ${PRETTY_NAME:-unknown}"
fi

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble setup not found at /opt/ros/humble/setup.bash"
  echo "This checker will not install another ROS distribution."
  exit 1
fi

source /opt/ros/humble/setup.bash
echo "ROS_DISTRO=${ROS_DISTRO:-unknown}"
echo "ROS_VERSION=${ROS_VERSION:-unknown}"
echo

packages=(
  ros_gz_sim ros_gz_bridge nav2_bringup nav2_msgs slam_toolbox
  robot_localization xacro robot_state_publisher rviz2 cv_bridge
  tf2_ros tf2_geometry_msgs message_filters diagnostic_msgs
)
missing=0

for package in "${packages[@]}"; do
  if ros2 pkg prefix "$package" >/dev/null 2>&1; then
    printf "FOUND   %s\n" "$package"
  else
    printf "MISSING %s\n" "$package"
    missing=$((missing + 1))
  fi
done

echo
python3 - <<'PY'
for name in ("cv2", "numpy", "yaml", "pytest"):
    try:
        module = __import__(name)
        print(f"PYTHON FOUND   {name} {getattr(module, '__version__', '')}")
    except Exception:
        print(f"PYTHON MISSING {name}")
PY

echo
if (( missing > 0 )); then
  echo "$missing ROS packages are missing. Nothing was installed."
  echo "Share this output before deciding how to handle missing dependencies."
else
  echo "All checked ROS packages are already available."
fi

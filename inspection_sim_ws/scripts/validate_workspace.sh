#!/usr/bin/env bash
# No apt/rosdep package installation or system package changes are performed.
# Avoid nounset while sourcing ROS: setup scripts may read intentionally unset variables.
set -eo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$WS_DIR"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "ROS 2 Humble is not installed at /opt/ros/humble." >&2
  exit 1
fi
source /opt/ros/humble/setup.bash

echo "[1/5] Validate XML, YAML and Python syntax"
python3 - <<'PY'
from pathlib import Path
import ast
import xml.etree.ElementTree as ET
import yaml

ET.parse(Path("src/industrial_inspection_robot/package.xml"))
ET.parse(Path("src/industrial_inspection_robot/worlds/industrial_plant.sdf"))
for path in Path("src/industrial_inspection_robot/config").glob("*.yaml"):
    with path.open(encoding="utf-8") as stream:
        yaml.safe_load(stream)
for path in Path("src/industrial_inspection_robot").rglob("*.py"):
    ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
print("XML, YAML and Python syntax checks passed.")
PY

echo "[2/5] Expand Xacro and parse generated URDF"
URDF_TMP="$(mktemp --suffix=.urdf)"
trap 'rm -f "$URDF_TMP"' EXIT
xacro src/industrial_inspection_robot/description/inspection_rover.urdf.xacro > "$URDF_TMP"
python3 - "$URDF_TMP" <<'PY'
import sys
import xml.etree.ElementTree as ET
ET.parse(sys.argv[1])
print("Xacro expansion and URDF XML parsing passed.")
PY

echo "[3/5] Check required ROS packages (read-only)"
required=(ros_gz_sim ros_gz_bridge nav2_bringup nav2_msgs slam_toolbox robot_localization)
missing=0
for package in "${required[@]}"; do
  if ros2 pkg prefix "$package" >/dev/null 2>&1; then
    echo "FOUND   $package"
  else
    echo "MISSING $package"
    missing=$((missing + 1))
  fi
done

if (( missing > 0 )); then
  echo "Missing dependencies detected. No installation was attempted." >&2
  exit 2
fi

echo "[4/5] Build workspace (writes only inside this workspace)"
colcon build --symlink-install
echo "[5/5] Run package tests"
colcon test --packages-select industrial_inspection_robot
colcon test-result --verbose

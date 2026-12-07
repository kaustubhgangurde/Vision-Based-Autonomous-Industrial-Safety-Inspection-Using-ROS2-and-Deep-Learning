#!/usr/bin/env bash
set -euo pipefail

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

package = Path("src/industrial_inspection_robot/package.xml")
world = Path("src/industrial_inspection_robot/worlds/industrial_plant.sdf")
ET.parse(package)
ET.parse(world)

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

echo "[3/5] Resolve ROS dependencies"
rosdep install --from-paths src --ignore-src -r -y

echo "[4/5] Build workspace"
colcon build --symlink-install

echo "[5/5] Run package tests"
colcon test --packages-select industrial_inspection_robot
colcon test-result --verbose

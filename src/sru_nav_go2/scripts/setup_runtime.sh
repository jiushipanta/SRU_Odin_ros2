#!/usr/bin/env bash
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "[ERROR] ROS 2 Humble not found at /opt/ros/humble" >&2
  exit 1
fi
source /opt/ros/humble/setup.bash

python3 -m pip install --user --upgrade -r "${PACKAGE_DIR}/requirements.txt"
python3 - <<'PY'
import cv2
import numpy
import onnxruntime
import rclpy
import scipy
import yaml
print('Runtime imports OK')
print('onnxruntime providers:', onnxruntime.get_available_providers())
PY

echo "Runtime setup complete. Build with: colcon build --symlink-install --packages-select sru_nav_go2"

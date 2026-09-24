#!/usr/bin/env bash
set -o pipefail

PKG_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PASS=0
FAIL=0
WARN=0

ok() { echo "  [PASS] $1"; PASS=$((PASS + 1)); }
fail() { echo "  [FAIL] $1"; FAIL=$((FAIL + 1)); }
warn() { echo "  [WARN] $1"; WARN=$((WARN + 1)); }
section() { echo; echo "=== $1 ==="; }

section "Environment"
if [[ -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
  ok "ROS 2 Humble installed"
else
  fail "/opt/ros/humble/setup.bash not found"
fi
if [[ "${CONDA_DEFAULT_ENV:-}" == "sru_nav_ros2" ]]; then
  ok "Conda environment sru_nav_ros2 active"
else
  warn "sru_nav_ros2 is not active; run setup_conda_env.sh --check for isolated validation"
fi
[[ "$(. /etc/os-release; echo "${VERSION_ID}")" == "22.04" ]] \
  && ok "Ubuntu 22.04" || warn "target OS is Ubuntu 22.04"
python3 -c 'import sys; assert sys.version_info[:2] == (3, 10)' \
  && ok "Python 3.10" || fail "Python 3.10 required"

section "Package layout"
required=(
  package.xml setup.py setup.cfg resource/sru_nav_go2 requirements.txt
  launch/sru_nav_go2.launch.py config/sru_nav.yaml
  models/vae_encoder.onnx models/nav_policy.onnx
  src/sru_nav_go2/model.py src/sru_nav_go2/navigation_policy_node.py
  src/sru_nav_go2/visualization.py src/sru_nav_go2/waypoint_manager.py
  src/sru_nav_go2/waypoint_runner.py scripts/setup_conda_env.sh
)
for path in "${required[@]}"; do
  [[ -e "${PKG_DIR}/${path}" ]] && ok "${path}" || fail "missing ${path}"
done

section "ROS 2 metadata and parameters"
grep -q '<build_type>ament_python</build_type>' "${PKG_DIR}/package.xml" \
  && ok "ament_python build type" || fail "ament_python export missing"
for key in depth_topic odom_topic joy_topic goal_topic cmd_vel_topic policy_scale \
           odom_twist_frame require_joystick depth_qos_depth odom_qos_depth; do
  grep -Eq "^[[:space:]]+${key}:" "${PKG_DIR}/config/sru_nav.yaml" \
    && ok "parameter ${key}" || fail "missing parameter ${key}"
done

section "Python and ONNX"
if PYTHONPATH="${PKG_DIR}/src:${PYTHONPATH:-}" python3 -m compileall -q \
    "${PKG_DIR}/src" "${PKG_DIR}/launch"; then
  ok "Python compilation"
else
  fail "Python compilation"
fi
if PYTHONPATH="${PKG_DIR}/src:${PYTHONPATH:-}" python3 -m pytest -q "${PKG_DIR}/test"; then
  ok "unit and ONNX tests"
else
  fail "unit and ONNX tests"
fi

section "Installed package (optional)"
if ros2 pkg prefix sru_nav_go2 >/dev/null 2>&1; then
  ok "sru_nav_go2 is discoverable"
  executables="$(ros2 pkg executables sru_nav_go2)"
  grep -q 'sru_nav_node' <<<"${executables}" && ok "sru_nav_node registered" \
    || fail "sru_nav_node not registered"
  grep -q 'waypoint_runner' <<<"${executables}" && ok "waypoint_runner registered" \
    || fail "waypoint_runner not registered"
  ros2 launch sru_nav_go2 sru_nav_go2.launch.py --show-args >/dev/null \
    && ok "launch file loads" || fail "launch file failed"
else
  warn "package not in current overlay; run colcon build and source install/setup.bash"
fi

section "Summary"
echo "  PASS=${PASS} FAIL=${FAIL} WARN=${WARN}"
[[ "${FAIL}" -eq 0 ]] || exit 1

#!/usr/bin/env bash
# One-command Conda bootstrap for ROS 2 Humble + sru_nav_go2.
# ROS itself remains installed under /opt/ros/humble. The Conda environment
# supplies Python 3.10, ONNX Runtime, numerical packages, and colcon.

set -eo pipefail

ENV_NAME="${ENV_NAME:-sru_nav_ros2}"
PYTHON_VERSION="${PYTHON_VERSION:-3.10}"
ROS_DISTRO_REQUIRED="${ROS_DISTRO_REQUIRED:-humble}"
COLCON_WS="${COLCON_WS:-${HOME}/sru_ws}"
CHECK_ONLY=false
BUILD_PACKAGE=false

usage() {
  cat <<USAGE
Usage: bash scripts/setup_conda_env.sh [--check] [--build]

  --check  Do not create/update the environment; only run validation.
  --build  Build sru_nav_go2 with Conda's colcon after installing dependencies.

Environment overrides:
  ENV_NAME=${ENV_NAME}
  PYTHON_VERSION=${PYTHON_VERSION}
  COLCON_WS=${COLCON_WS}
USAGE
}

while (($#)); do
  case "$1" in
    --check) CHECK_ONLY=true ;;
    --build) BUILD_PACKAGE=true ;;
    -h|--help) usage; exit 0 ;;
    *) echo "[ERROR] Unknown argument: $1" >&2; usage; exit 2 ;;
  esac
  shift
done

if [[ ! -f "/opt/ros/${ROS_DISTRO_REQUIRED}/setup.bash" ]]; then
  echo "[ERROR] ROS 2 Humble is not installed at /opt/ros/humble." >&2
  exit 1
fi

if [[ -n "${ROS_DISTRO:-}" && "${ROS_DISTRO}" != "${ROS_DISTRO_REQUIRED}" ]]; then
  echo "[ERROR] ROS_DISTRO=${ROS_DISTRO}; start a fresh shell before configuring Humble." >&2
  exit 1
fi

if (( $(date +%s) < 1735689600 )); then
  echo "[ERROR] System clock is earlier than 2025; HTTPS certificate checks will fail." >&2
  echo "        Enable NTP with: sudo timedatectl set-ntp true" >&2
  exit 1
fi

find_conda() {
  if command -v conda >/dev/null 2>&1; then
    command -v conda
    return
  fi
  local candidate
  for candidate in \
      "${HOME}/miniforge3/bin/conda" \
      "${HOME}/mambaforge/bin/conda" \
      "${HOME}/miniconda3/bin/conda"; do
    if [[ -x "${candidate}" ]]; then
      echo "${candidate}"
      return
    fi
  done
  return 1
}

CONDA_EXE_PATH="$(find_conda || true)"
if [[ -z "${CONDA_EXE_PATH}" ]]; then
  cat >&2 <<'MSG'
[ERROR] Conda was not found. On Jetson/ARM64, install Miniforge first:

  wget https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-Linux-aarch64.sh
  bash Miniforge3-Linux-aarch64.sh -b -p "$HOME/miniforge3"
  source "$HOME/miniforge3/etc/profile.d/conda.sh"

Then rerun this script.
MSG
  exit 1
fi

CONDA_BASE="$(${CONDA_EXE_PATH} info --base)"
# shellcheck disable=SC1091
source "${CONDA_BASE}/etc/profile.d/conda.sh"
export ANACONDA_ANON_USAGE=false

if [[ "${CHECK_ONLY}" == false ]]; then
  if conda env list | awk '{print $1}' | grep -Fxq "${ENV_NAME}"; then
    echo "[INFO] Reusing Conda environment '${ENV_NAME}'."
  else
    echo "[INFO] Creating '${ENV_NAME}' with Python ${PYTHON_VERSION}."
    conda create -y -n "${ENV_NAME}" -c conda-forge \
      "python=${PYTHON_VERSION}" pip
  fi
fi

if ! conda env list | awk '{print $1}' | grep -Fxq "${ENV_NAME}"; then
  echo "[ERROR] Conda environment '${ENV_NAME}' does not exist." >&2
  exit 1
fi

conda activate "${ENV_NAME}"
export PYTHONNOUSERSITE=1
# Source ROS after Conda so ROS Python packages are added to this interpreter.
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO_REQUIRED}/setup.bash"

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PACKAGE_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

if [[ "${CHECK_ONLY}" == false ]]; then
  echo "[INFO] Installing isolated runtime and build dependencies."
  python -m pip install --upgrade pip
  python -m pip install -r "${PACKAGE_DIR}/requirements.txt"
  # launch needs lark; rosidl generators on Humble require EmPy 3.x.
  python -m pip install \
    "pytest>=6,<7" "colcon-common-extensions>=0.3,<1" \
    "lark>=0.12,<2" "empy==3.3.4" "catkin_pkg>=0.5,<2" \
    "jinja2>=3,<4" "typeguard>=2,<5"
fi

if [[ "$(python -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')" != "3.10" ]]; then
  echo "[ERROR] Conda Python must be 3.10 to match ROS 2 Humble on Ubuntu 22.04." >&2
  exit 1
fi

export SRU_PACKAGE_DIR="${PACKAGE_DIR}"
python - <<'PY'
import os
import platform
import sys

modules = ('numpy', 'scipy', 'cv2', 'yaml', 'onnxruntime', 'rclpy', 'cv_bridge')
print(f"Python: {sys.version.split()[0]} ({platform.machine()})")
print(f"Prefix: {sys.prefix}")
for name in modules:
    module = __import__(name)
    print(f"  [OK] {name:12s} {getattr(module, '__version__', '')}")

import onnxruntime as ort
providers = ort.get_available_providers()
print('ORT providers:', providers)
if 'CPUExecutionProvider' not in providers:
    raise RuntimeError('CPUExecutionProvider is unavailable')

models = os.path.join(os.environ['SRU_PACKAGE_DIR'], 'models')
for filename in ('vae_encoder.onnx', 'nav_policy.onnx'):
    path = os.path.join(models, filename)
    session = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
    print(f"  [OK] {filename}: {[item.name for item in session.get_inputs()]}")
PY

if [[ "${BUILD_PACKAGE}" == true ]]; then
  if [[ ! -d "${COLCON_WS}/src" ]]; then
    echo "[ERROR] ${COLCON_WS}/src does not exist." >&2
    exit 1
  fi
  echo "[INFO] Building sru_nav_go2 using Conda Python: $(command -v python)"
  cd "${COLCON_WS}"
  python -m colcon build --symlink-install --packages-select sru_nav_go2
fi

EXECUTABLE="${COLCON_WS}/install/sru_nav_go2/lib/sru_nav_go2/sru_nav_node"
if [[ -f "${EXECUTABLE}" ]]; then
  SHEBANG="$(head -n 1 "${EXECUTABLE}")"
  echo "Installed node shebang: ${SHEBANG}"
  if [[ "${SHEBANG}" != *"${CONDA_PREFIX}"* ]]; then
    echo "[WARN] Node was not built with this Conda environment. Rebuild with:" >&2
    echo "       bash ${SCRIPT_DIR}/setup_conda_env.sh --build" >&2
  fi
fi

cat <<DONE

[DONE] Conda environment '${ENV_NAME}' is ready.

For an interactive build shell:
  source "${CONDA_BASE}/etc/profile.d/conda.sh"
  conda activate "${ENV_NAME}"
  export PYTHONNOUSERSITE=1
  source /opt/ros/${ROS_DISTRO_REQUIRED}/setup.bash
  cd "${COLCON_WS}"
  python -m colcon build --symlink-install --packages-select sru_nav_go2

Normal launch (activates Conda automatically):
  ENV_NAME=${ENV_NAME} COLCON_WS="${COLCON_WS}" bash "${PACKAGE_DIR}/scripts/launch_sru_nav.sh"
DONE

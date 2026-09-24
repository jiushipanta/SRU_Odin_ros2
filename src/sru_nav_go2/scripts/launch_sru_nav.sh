#!/usr/bin/env bash
set -eo pipefail

COLCON_WS="${COLCON_WS:-${HOME}/sru_ws}"
ENV_NAME="${ENV_NAME:-sru_nav_ros2}"
USE_CONDA="${USE_CONDA:-1}"
START_JOY=true
PUBLISH_STATIC_TF=true
REQUIRE_JOYSTICK=true
NODE_ONLY=false
EXTRA_ARGS=()

while (($#)); do
  case "$1" in
    --no-joy) START_JOY=false ;;
    --no-tf) PUBLISH_STATIC_TF=false ;;
    --no-deadman) REQUIRE_JOYSTICK=false ;;
    --node-only) NODE_ONLY=true ;;
    --) shift; EXTRA_ARGS+=("$@"); break ;;
    *) EXTRA_ARGS+=("$1") ;;
  esac
  shift
done

if [[ "${USE_CONDA}" == "1" ]]; then
  CONDA_EXE_PATH="$(command -v conda || true)"
  if [[ -z "${CONDA_EXE_PATH}" ]]; then
    for candidate in "${HOME}/miniforge3/bin/conda" \
                     "${HOME}/mambaforge/bin/conda" \
                     "${HOME}/miniconda3/bin/conda"; do
      if [[ -x "${candidate}" ]]; then
        CONDA_EXE_PATH="${candidate}"
        break
      fi
    done
  fi
  if [[ -z "${CONDA_EXE_PATH}" ]]; then
    echo "[ERROR] Conda not found; run scripts/setup_conda_env.sh first." >&2
    exit 1
  fi
  CONDA_BASE="$(${CONDA_EXE_PATH} info --base)"
  # shellcheck disable=SC1091
  source "${CONDA_BASE}/etc/profile.d/conda.sh"
  conda activate "${ENV_NAME}"
  export PYTHONNOUSERSITE=1
fi

source /opt/ros/humble/setup.bash
if [[ ! -f "${COLCON_WS}/install/setup.bash" ]]; then
  echo "[ERROR] ${COLCON_WS}/install/setup.bash not found; build the workspace first." >&2
  exit 1
fi
source "${COLCON_WS}/install/setup.bash"

if [[ "${NODE_ONLY}" == true ]]; then
  CONFIG="$(ros2 pkg prefix --share sru_nav_go2)/config/sru_nav.yaml"
  exec ros2 run sru_nav_go2 sru_nav_node --ros-args \
    --params-file "${CONFIG}" -p require_joystick:="${REQUIRE_JOYSTICK}" "${EXTRA_ARGS[@]}"
fi

exec ros2 launch sru_nav_go2 sru_nav_go2.launch.py \
  start_joy:="${START_JOY}" publish_static_tf:="${PUBLISH_STATIC_TF}" \
  require_joystick:="${REQUIRE_JOYSTICK}" "${EXTRA_ARGS[@]}"

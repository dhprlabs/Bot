#!/usr/bin/env bash
# AGV Central Dashboard Backend Launcher
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
VENV_PYTHON="${WORKSPACE_ROOT}/Bot/Software/Segmentation_Model/.venv/bin/python3"

echo "========================================================"
echo " Starting AGV Dashboard Backend on Jetson Orin Nano"
echo "========================================================"

# Source ROS 2 environments
if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
fi

if [ -f "${WORKSPACE_ROOT}/Bot/Software/Ros/install/setup.bash" ]; then
    source "${WORKSPACE_ROOT}/Bot/Software/Ros/install/setup.bash"
fi

# Pick python environment
if [ -x "${VENV_PYTHON}" ]; then
    PYTHON_CMD="${VENV_PYTHON}"
    echo "[ENV] Using Segmentation_Model .venv: ${PYTHON_CMD}"
else
    PYTHON_CMD="python3"
    echo "[ENV] Using system python3: $(which python3)"
fi

exec "${PYTHON_CMD}" "${SCRIPT_DIR}/dashboard_backend.py" "$@"

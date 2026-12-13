#!/usr/bin/env bash
# ================================================================
# JetBot Unified Dashboard Service Runner (Backend + Frontend)
# ================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
cd "${SCRIPT_DIR}"

# 1. Source ROS 2 environments
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-5}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"

if [ -f "/opt/ros/humble/setup.bash" ]; then
    source /opt/ros/humble/setup.bash
fi

if [ -f "${WORKSPACE_ROOT}/Bot/Software/Ros/install/setup.bash" ]; then
    source "${WORKSPACE_ROOT}/Bot/Software/Ros/install/setup.bash"
fi

# 2. Cleanup handler for graceful shutdown
cleanup() {
    echo -e "\n[DASHBOARD SERVICE] Stopping backend and frontend processes..."
    if [ -n "$BACKEND_PID" ]; then
        kill -TERM "$BACKEND_PID" 2>/dev/null || true
    fi
    if [ -n "$VITE_PID" ]; then
        kill -TERM "$VITE_PID" 2>/dev/null || true
    fi
    wait "$BACKEND_PID" 2>/dev/null || true
    wait "$VITE_PID" 2>/dev/null || true
    echo "[DASHBOARD SERVICE] All dashboard processes terminated."
    exit 0
}

trap cleanup SIGINT SIGTERM SIGHUP

echo "=========================================================="
echo " Starting JetBot Unified Dashboard (Vite + Python Backend)"
echo " Workspace: ${WORKSPACE_ROOT}"
echo "=========================================================="

# 3. Launch Python Backend
"${SCRIPT_DIR}/start_backend.sh" "$@" &
BACKEND_PID=$!
echo "[DASHBOARD SERVICE] Backend launched (PID: ${BACKEND_PID})"

# 4. Launch Frontend Dev Server
npm run dev &
VITE_PID=$!
echo "[DASHBOARD SERVICE] Vite UI launched (PID: ${VITE_PID})"

echo "[DASHBOARD SERVICE] System online at http://0.0.0.0:5173"

# 5. Supervise both processes
wait -n "$BACKEND_PID" "$VITE_PID" || true
cleanup

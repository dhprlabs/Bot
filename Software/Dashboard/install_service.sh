#!/usr/bin/env bash
# ================================================================
# JetBot Dashboard systemd Service Installer
# ================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVICE_FILE="jetbot-dashboard.service"

echo "=========================================================="
echo " Installing ${SERVICE_FILE} on Jetson Orin Nano"
echo "=========================================================="

if [ "$EUID" -ne 0 ]; then
    echo "[INFO] Re-running with sudo..."
    sudo bash "$0" "$@"
    exit 0
fi

cp "${SCRIPT_DIR}/${SERVICE_FILE}" "/etc/systemd/system/${SERVICE_FILE}"
systemctl daemon-reload
systemctl enable "${SERVICE_FILE}"

echo "=========================================================="
echo " Service successfully installed and enabled on boot!"
echo "=========================================================="
echo " Management commands:"
echo "   Start now:    sudo systemctl start ${SERVICE_FILE}"
echo "   Stop now:     sudo systemctl stop ${SERVICE_FILE}"
echo "   Check status: sudo systemctl status ${SERVICE_FILE}"
echo "   Live logs:    journalctl -u ${SERVICE_FILE} -f"
echo "=========================================================="

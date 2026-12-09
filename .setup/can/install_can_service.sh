#!/bin/bash
# Installs the usv-can systemd service that starts the CAN interface and the
# usv_can ROS 2 node at boot. Run once per device with: sudo bash install_can_service.sh
#
# Prerequisites:
#   - The CAN interface rename rule must be installed (setup_can_rename.sh or
#     equivalent udev rule defining can_vtec).
#   - The workspace must be built (install/setup.bash must exist).

set -e

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SERVICE_FILE="$SCRIPT_DIR/../files/can-usv.service"
DEST="/etc/systemd/system/can-usv.service"

if [ "$EUID" -ne 0 ]; then
    echo "Please run as root: sudo bash $0"
    exit 1
fi

if [ ! -f "$SERVICE_FILE" ]; then
    echo "Error: $SERVICE_FILE not found"
    exit 1
fi

cp "$SERVICE_FILE" "$DEST"
echo "Installed $DEST"

systemctl daemon-reload
systemctl enable can-usv.service
echo "Service enabled. Start it now with: sudo systemctl start can-usv"
echo "Or reboot to have it start automatically."

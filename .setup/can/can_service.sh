#!/bin/bash
# Entrypoint for the usv-can systemd service (runs as root).
# Configures the can_vtec SocketCAN interface (gs_usb adapter) and launches
# the usv_can ROS 2 node. Installed by install_can_service.sh.

set -e

CAN_IFACE="can_vtec"
CAN_BITRATE=125000
ROS_DISTRO="humble"
WS_INSTALL="/home/vanttec/vanttec_usv/install"

# Wait for the CAN interface to appear (adapter enumeration / rename rule).
for _ in $(seq 1 30); do
    if ip link show "$CAN_IFACE" &>/dev/null; then
        break
    fi
    sleep 1
done

if ! ip link show "$CAN_IFACE" &>/dev/null; then
    echo "Error: $CAN_IFACE not found after waiting" >&2
    exit 1
fi

# Configure the interface (same as start_can.sh).
modprobe can
modprobe can_raw
ip link set "$CAN_IFACE" down
ip link set "$CAN_IFACE" type can bitrate "$CAN_BITRATE"
ip link set "$CAN_IFACE" up

# ROS environment.
# Note: HOME is not set for systemd system services by default; rcutils requires it
# to resolve the ROS logging directory (~/.ros/log).
export HOME="${HOME:-/root}"
source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$WS_INSTALL/setup.bash"
export ROS_DOMAIN_ID=46

# Hand over to systemd via exec.
exec ros2 launch usv_can can_launch.py can_interface:="$CAN_IFACE"

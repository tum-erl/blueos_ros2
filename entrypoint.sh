#!/bin/bash
set -e

# ROS-Umgebung einrichten
source /opt/ros/jazzy/setup.bash
source /workspace/install/setup.bash

# Auf GPS-Gerät warten
while [ ! -e "$UBLOX_DEVICE" ]; do
  echo "Waiting for GPS device at $UBLOX_DEVICE ..."
  sleep 1
done

echo "Using GPS device: $UBLOX_DEVICE"

# Node starten
exec ros2 launch ublox_gps ublox_gps_node-launch.py \
  device:="$UBLOX_DEVICE" baudrate:="$UBLOX_BAUDRATE"

#!/bin/bash
set -e
source /opt/ros/${ROS_DISTRO}/setup.bash
source ${XARM_WS}/install/setup.bash
exec "$@"

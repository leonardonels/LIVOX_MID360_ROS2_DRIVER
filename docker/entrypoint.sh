#!/bin/bash
set -e
source "/opt/ros/${ROS_DISTRO}/setup.bash"
source /opt/livox_ws/install/setup.bash
exec "$@"

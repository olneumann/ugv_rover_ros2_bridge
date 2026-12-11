#!/bin/sh
# The rover Docker daemon starts this. ROS is sourced here so a create()
# from the camera page does not have to rebuild the library path.
# set -u aborts setup.sh: AMENT_TRACE_SETUP_FILES is unset, and the
# container exits before it subscribes to the camera.
set -e
. /opt/ros/jazzy/setup.sh
export PYTHONPATH="/opt/ugv_rover_autonomy${PYTHONPATH:+:$PYTHONPATH}"
exec python3 -m ugv_rover_autonomy

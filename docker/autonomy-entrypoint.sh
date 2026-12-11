#!/bin/sh
# The rover Docker daemon starts this. ROS is sourced here so a create()
# from the camera page does not have to rebuild the library path.
set -eu
. /opt/ros/jazzy/setup.sh
export PYTHONPATH="/opt/ugv_rover_autonomy${PYTHONPATH:+:$PYTHONPATH}"
exec python3 -m ugv_rover_autonomy

#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
source /opt/pick_place_ws/install/setup.bash
exec "$@"

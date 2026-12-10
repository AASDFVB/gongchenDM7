#!/bin/bash
# one-shot launcher: viser 3D viewer for ReBot arm (browser-based, no RViz)
set -e
cd "$(dirname "$0")"          # gongchenDM7

source /opt/ros/jazzy/setup.bash
source ros2_ws_skeleton/install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

PORT="${1:-8080}"
exec .venv_viser/bin/python ros2_ws_skeleton/tools/viser_viewer.py --port "$PORT"

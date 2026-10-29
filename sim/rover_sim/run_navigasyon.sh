#!/bin/bash
# Container içinde otonom navigasyon düğümünü başlatır
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export PYTHONPATH="$HOME/rover_sim:$PYTHONPATH"
exec python3 ~/rover_sim/rover_nav.py "$@"


#!/bin/bash
# Algo Otonom Navigasyon ve Engelden Kaçış Düğümünü Başlatır.
exec docker exec -it rover_sim bash -ic '
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
exec ~/algo/build/waypoint_follower_node --ros-args -p use_sim_time:=true "$@"
' _ "$@"


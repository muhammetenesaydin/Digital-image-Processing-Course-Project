#!/bin/bash
# Terminal: RViz2 Görselleştirme (Lidar, ZED Kamera, TF, Odometri ve Waypoint rotasını gösterir).
# Örnek kullanım:
#   ./rviz.sh
exec docker exec -it -e DISPLAY="${DISPLAY:-:1}" rover_sim bash -ic '
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
exec rviz2 -d ~/rover_sim/config/rover_sim.rviz --ros-args -p use_sim_time:=true "$@"
' _ "$@"


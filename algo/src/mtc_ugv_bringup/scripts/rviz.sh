#!/bin/bash
# ==============================================================================
# MTC UGV — RViz2 Görselleştirici Başlatıcı
# ==============================================================================

if [ -f /.dockerenv ]; then
    source /opt/ros/humble/setup.bash
    exec rviz2 -d /home/ros/rover_sim/config/rover_sim.rviz "$@"
else
    exec docker exec -it rover_sim bash -ic '
    source /opt/ros/humble/setup.bash
    exec rviz2 -d /home/ros/rover_sim/config/rover_sim.rviz "$@"
    ' _ "$@"
fi


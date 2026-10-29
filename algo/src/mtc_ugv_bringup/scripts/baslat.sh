#!/bin/bash
# ==============================================================================
# MTC UGV — Otonom Sürüş Başlatıcı (Varsayılan: Şerit Takip & Hector SLAM)
# Kullanım:
#   ./baslat.sh          -> Şerit Takip & Hector SLAM (Kamera + LiDAR)
#   ./baslat.sh waypoint -> GPS / CSV Waypoint Takipçisi
# ==============================================================================

NODE="lane_follower_node"
if [ "$1" == "waypoint" ]; then
    NODE="waypoint_follower_node"
    shift
elif [ "$1" == "serit" ] || [ "$1" == "lane" ]; then
    shift
fi

echo ">>> [MTC UGV] Başlatılıyor: $NODE"

if [ -f /.dockerenv ]; then
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    exec ~/algo/build/$NODE --ros-args -p use_sim_time:=true "$@"
else
    exec docker exec -it rover_sim bash -ic "
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    exec ~/algo/build/$NODE --ros-args -p use_sim_time:=true \"\$@\"
    " _ "$@"
fi


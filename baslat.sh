#!/bin/bash
# ==============================================================================
# MTC UGV — Otonom Sürüş Algoritması Başlatıcı
# Terminal 4'te çalıştırılır:
#   ./baslat.sh          -> Şerit Takip & Engel Kaçınma (lane_follower_node)
#   ./baslat.sh waypoint -> GPS / CSV Waypoint Takipçisi (waypoint_follower_node)
# ==============================================================================
set -e
ROOT_DIR="/home/enes/Desktop/UGV"
if [ ! -d "$ROOT_DIR" ]; then
    ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
fi

NODE="lane_follower_node"
if [ "$1" == "waypoint" ]; then
    NODE="waypoint_follower_node"
    shift
elif [ "$1" == "serit" ] || [ "$1" == "lane" ]; then
    shift
fi

echo "=================================================="
echo ">>> [MTC UGV] Otonom Sürüş Başlatılıyor: $NODE"
echo ">>> [AYAR DOSYASI] /home/ros/algo/config/arac_ayarlari.yaml"
echo "=================================================="

if [ -f /.dockerenv ]; then
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    exec /home/ros/algo/build/$NODE --ros-args --params-file /home/ros/algo/config/arac_ayarlari.yaml -p use_sim_time:=true "$@"
else
    if ! docker inspect -f '{{.State.Running}}' rover_sim 2>/dev/null | grep -q true; then
        echo ">>> [MTC UGV] 'rover_sim' konteyneri başlatılıyor..."
        xhost +local: >/dev/null 2>&1 || true
        (cd "$ROOT_DIR/sim" && docker compose up -d)
    fi
    exec docker exec -it rover_sim bash -ic "
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    exec /home/ros/algo/build/$NODE --ros-args --params-file /home/ros/algo/config/arac_ayarlari.yaml -p use_sim_time:=true \"\$@\"
    " _ "$@"
fi

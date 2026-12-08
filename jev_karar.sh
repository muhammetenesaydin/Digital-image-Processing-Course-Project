#!/bin/bash
# ==============================================================================
# MTC UGV — ROS 2 Jev AI Taktik Karar Düğümü Başlatıcı
# Kullanım: ./jev_karar.sh
# ==============================================================================
set -e
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=================================================="
echo ">>> [JEV AI] ROS 2 Taktik Karar Düğümü Başlatılıyor..."
echo ">>> Yayın Konusu: /jev/decision"
echo "=================================================="

if [ -f /.dockerenv ]; then
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    exec python3 /home/ros/algo/jev_ai/jev_decision_node.py --ros-args -p use_sim_time:=true "$@"
else
    if ! docker inspect -f '{{.State.Running}}' rover_sim 2>/dev/null | grep -q true; then
        echo ">>> [MTC UGV] 'rover_sim' konteyneri başlatılıyor..."
        xhost +local: >/dev/null 2>&1 || true
        (cd "$ROOT_DIR/sim" && docker compose up -d)
    fi
    exec docker exec -it rover_sim bash -ic "
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    exec python3 /home/ros/algo/jev_ai/jev_decision_node.py --ros-args -p use_sim_time:=true \"\$@\"
    " _ "$@"
fi

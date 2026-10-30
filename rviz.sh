#!/bin/bash
# ==============================================================================
# MTC UGV — RViz2 Görselleştirme Başlatıcı
# Terminal 3'te çalıştırılır: LiDAR, kamera, TF, odometri, SLAM haritası, rota.
# Yapılandırma: sim/rover_sim/config/rover_sim.rviz
# ==============================================================================
set -e
ROOT_DIR="/home/enes/Desktop/UGV"
if [ ! -d "$ROOT_DIR" ]; then
    ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
fi

echo "=================================================="
echo ">>> [MTC UGV] RViz2 Görselleştirme Başlatılıyor..."
echo "=================================================="

if [ -f /.dockerenv ]; then
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    exec rviz2 -d ~/rover_sim/config/rover_sim.rviz --ros-args -p use_sim_time:=true "$@"
fi

# Konteyner çalışmıyorsa başlat
if ! docker inspect -f '{{.State.Running}}' rover_sim 2>/dev/null | grep -q true; then
    echo ">>> [MTC UGV] 'rover_sim' konteyneri başlatılıyor..."
    xhost +local: >/dev/null 2>&1 || true
    (cd "$ROOT_DIR/sim" && docker compose up -d)
fi

xhost +local: >/dev/null 2>&1 || true

exec docker exec -it -e DISPLAY="${DISPLAY:-:1}" rover_sim bash -ic '
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash 2>/dev/null || true
exec rviz2 -d ~/rover_sim/config/rover_sim.rviz --ros-args -p use_sim_time:=true "$@"
' _ "$@"

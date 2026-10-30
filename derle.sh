#!/bin/bash
# ==============================================================================
# MTC UGV — C++ Düğümlerini Derleme Betiği
# Kullanım: ./derle.sh
# ==============================================================================
set -e
ROOT_DIR="/home/enes/Desktop/UGV"
if [ ! -d "$ROOT_DIR" ]; then
    ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
fi

if [ -f /.dockerenv ]; then
    echo "=================================================="
    echo ">>> [MTC UGV] Konteyner içinde derleniyor..."
    echo "=================================================="
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    cd /home/ros/algo
    mkdir -p build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release
    make -j$(nproc)
    echo ">>> [BAŞARILI] Düğümler derlendi!"
else
    if ! docker inspect -f '{{.State.Running}}' rover_sim 2>/dev/null | grep -q true; then
        echo ">>> [MTC UGV] 'rover_sim' konteyneri başlatılıyor..."
        (cd "$ROOT_DIR/sim" && docker compose up -d)
    fi
    echo "=================================================="
    echo ">>> [MTC UGV] rover_sim konteyneri içinde derleniyor..."
    echo "=================================================="
    docker exec -it rover_sim bash -ic '
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    cd /home/ros/algo
    mkdir -p build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release
    make -j$(nproc)
    '
    echo ">>> [BAŞARILI] Düğümler derlendi!"
fi

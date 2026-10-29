#!/bin/bash
# ==============================================================================
# MTC UGV — Derleme Betiği (Build Script)
# ==============================================================================
set -e

if [ -f /.dockerenv ]; then
    echo ">>> [MTC UGV] Konteyner içinde derleniyor..."
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    cd ~/algo
    mkdir -p build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release
    make -j$(nproc)
    echo ">>> [BAŞARILI] MTC UGV düğümleri derlendi!"
else
    echo ">>> [MTC UGV] Host üzerinden container içinde derleniyor..."
    docker exec -it rover_sim bash -ic '
    source /opt/ros/humble/setup.bash
    source ~/ros2_ws/install/setup.bash 2>/dev/null || true
    cd ~/algo
    mkdir -p build && cd build
    cmake .. -DCMAKE_BUILD_TYPE=Release
    make -j$(nproc)
    '
    echo ">>> [BAŞARILI] MTC UGV düğümleri derlendi!"
fi


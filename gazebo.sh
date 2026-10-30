#!/bin/bash
# ==============================================================================
# MTC UGV — Gazebo Simülasyonu Başlatıcı
# Terminal 2'de çalıştırılır: Gazebo Harmonic ve araç modelini açar.
# ==============================================================================
set -e
ROOT_DIR="/home/enes/Desktop/UGV"
if [ ! -d "$ROOT_DIR" ]; then
    ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
fi

# 1. Konteyner çalışmıyorsa başlat
if ! docker inspect -f '{{.State.Running}}' rover_sim 2>/dev/null | grep -q true; then
    echo ">>> [MTC UGV] 'rover_sim' konteyneri başlatılıyor..."
    xhost +local: >/dev/null 2>&1 || true
    (cd "$ROOT_DIR/sim" && docker compose up -d)
fi

xhost +local: >/dev/null 2>&1 || true

echo "=================================================="
echo ">>> [MTC UGV] Gazebo Simülasyonu Başlatılıyor..."
echo "=================================================="
if [ $# -eq 0 ]; then
    exec docker exec -it -e DISPLAY="${DISPLAY:-:1}" rover_sim bash -ic '~/rover_sim/run_gazebo.sh world:=aracparkur1'
else
    exec docker exec -it -e DISPLAY="${DISPLAY:-:1}" rover_sim bash -ic '~/rover_sim/run_gazebo.sh "$@"' _ "$@"
fi

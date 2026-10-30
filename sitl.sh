#!/bin/bash
# ==============================================================================
# MTC UGV — ArduPilot SITL & MAVProxy Başlatıcı
# Terminal 1'de çalıştırılır: SITL otopilot ve MAVProxy Konsol/Haritayı açar.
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
echo ">>> [MTC UGV] ArduPilot SITL + MAVProxy Başlatılıyor..."
echo "=================================================="
exec docker exec -it -e DISPLAY="${DISPLAY:-:1}" rover_sim bash -ic '~/rover_sim/run_sitl.sh "$@"' _ "$@"

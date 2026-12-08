#!/bin/bash
# ==============================================================================
# MTC UGV — Simülasyon ve Düğümleri Durdurma Betiği
# Kullanım:
#   ./durdur.sh         -> Süreçleri sonlandırır (konteyner açık kalır)
#   ./durdur.sh --kapat -> Konteyneri de tamamen kapatır (docker compose down)
# ==============================================================================
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=================================================="
echo ">>> [MTC UGV] Süreçler durduruluyor..."
echo "=================================================="
if [ -f /.dockerenv ]; then
    ~/rover_sim/stop.sh "$@"
else
    docker exec -it rover_sim bash -ic '~/rover_sim/stop.sh "$@"' _ "$@" 2>/dev/null || true
    if [ "$1" = "--kapat" ] || [ "$1" = "--down" ]; then
        echo ">>> [MTC UGV] Docker konteyneri tamamen kapatılıyor..."
        (cd "$ROOT_DIR/sim" && docker compose down)
    fi
fi
echo ">>> [MTC UGV] Durdurma işlemi tamamlandı."

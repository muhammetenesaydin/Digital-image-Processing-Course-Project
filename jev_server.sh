#!/bin/bash
# ==============================================================================
# MTC UGV — Yerel Tiny-Jev (/v1/systemone) HTTP Sunucusu Başlatıcı (Host)
# Kullanım: ./jev_server.sh
# ==============================================================================
set -e
ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "=================================================="
echo ">>> [JEV AI] Yerel Tiny-Jev (/v1/systemone) Sunucusu Başlatılıyor..."
echo ">>> Adres: http://127.0.0.1:8090/v1/systemone"
echo "=================================================="
exec python3 "$ROOT_DIR/algo/jev_ai/jev_server.py" "$@"

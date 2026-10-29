#!/bin/bash
# MTC UGV — Kamera Tabanlı Şerit Takip ve Hector SLAM Başlatıcı
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec "$DIR/baslat.sh" serit "$@"


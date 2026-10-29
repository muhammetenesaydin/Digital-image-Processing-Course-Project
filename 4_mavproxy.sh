#!/bin/bash
# Terminal: MAVProxy Konsolu ve Canlı Haritayı (--console --map) Başlatır.
cd "$(dirname "$(readlink -f "$0")")" || exit 1
./sim/mavproxy.sh "$@"


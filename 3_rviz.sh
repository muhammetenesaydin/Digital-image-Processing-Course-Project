#!/bin/bash
# Terminal: RViz2 Görselleştiriciyi Başlatır.
cd "$(dirname "$(readlink -f "$0")")" || exit 1
./sim/rviz.sh "$@"


#!/bin/bash
# Terminal: Algo Otonom Seyrüsefer ve Engelden Kaçış Düğümünü Başlatır.
cd "$(dirname "$(readlink -f "$0")")" || exit 1
./algo/calistir.sh "$@"


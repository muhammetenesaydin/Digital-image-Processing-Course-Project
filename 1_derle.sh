#!/bin/bash
# Terminal: Algo Projesini Container İçinde Derler.
cd "$(dirname "$(readlink -f "$0")")" || exit 1
./algo/derle.sh "$@"


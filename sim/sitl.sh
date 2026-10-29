#!/bin/bash
# Terminal 1: SITL + DDS ajanı + MAVProxy konsolu ve haritası (--console --map).
xhost +local: >/dev/null 2>&1
exec docker exec -it -e DISPLAY="${DISPLAY:-:1}" rover_sim bash -ic '~/rover_sim/run_sitl.sh "$@"' _ "$@"

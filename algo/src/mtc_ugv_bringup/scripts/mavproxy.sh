#!/bin/bash
# ==============================================================================
# MTC UGV — MAVProxy Otopilot Konsolu Başlatıcı
# ==============================================================================

if [ -f /.dockerenv ]; then
    exec mavproxy.py --master=udp:127.0.0.1:14550 --console --map "$@"
else
    exec docker exec -it rover_sim bash -ic '
    exec mavproxy.py --master=udp:127.0.0.1:14550 --console --map "$@"
    ' _ "$@"
fi


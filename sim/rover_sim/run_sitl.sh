#!/bin/bash
# Container içinde: eski SITL'i temizle, sonra SITL + DDS ajanını ve ardından interaktif MAVProxy (--console --map) başlat.
~/rover_sim/stop.sh sitl
source ~/ros2_ws/install/setup.bash
export GZ_VERSION=harmonic

# 1. SITL ve micro-ROS DDS ajanını arka planda başlat
ros2 launch ~/rover_sim/launch/sitl.launch.py "$@" &
SITL_PID=$!

cleanup() {
    echo "SITL ve MAVProxy durduruluyor..."
    kill "$SITL_PID" 2>/dev/null
    ~/rover_sim/stop.sh sitl
}
trap cleanup EXIT INT TERM

# 2. SITL ve MAVLink portunun (14550) hazır olması için bekle
echo ">>> ArduPilot SITL arka planda başlatılıyor..."
sleep 4

# 3. MAVProxy'yi interaktif konsol ve canlı harita ile başlat
echo ">>> MAVProxy konsolu ve haritası açılıyor..."
mavproxy.py --master=udpin:127.0.0.1:14550 --console --map

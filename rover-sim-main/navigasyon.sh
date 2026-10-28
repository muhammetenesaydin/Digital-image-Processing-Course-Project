#!/bin/bash
# Terminal 3 veya 4: Otonom Parkur Navigasyonu (container içinde çalışır).
# Örnek kullanım:
#   ./navigasyon.sh
#   ./navigasyon.sh --ros-args -p max_speed_pwm:=1800
exec docker exec -it rover_sim bash -ic '~/rover_sim/run_navigasyon.sh "$@"' _ "$@"


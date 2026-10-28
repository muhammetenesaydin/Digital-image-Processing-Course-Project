#!/bin/bash
# Terminal 3 veya 4: Derlenmiş C++ Navigasyon Düğümünü Başlatır.
# Örnek kullanım:
#   ./navigasyon_cpp.sh
#   ./navigasyon_cpp.sh --ros-args -p max_speed_pwm:=1800

exec docker exec -it rover_sim bash -ic '
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
exec ~/rover_sim/rover_nav_cpp/build/rover_nav_node "$@"
' _ "$@"


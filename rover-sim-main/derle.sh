#!/bin/bash
# C++ Navigasyon projesini container içinde derler.
# Host'ta kendi editörünüzde (VSCode / Antigravity IDE) C++ kodunu düzenledikten sonra
# terminalden sadece './derle.sh' yazmanız yeterlidir.

echo ">>> C++ rover_nav_cpp derleniyor..."
docker exec -it rover_sim bash -ic '
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd ~/rover_sim/rover_nav_cpp
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
'
STATUS=$?
if [ $STATUS -eq 0 ]; then
    echo ">>> [BAŞARILI] C++ düğümü derlendi: ~/rover_sim/rover_nav_cpp/build/rover_nav_node"
else
    echo ">>> [HATA] Derleme başarısız oldu (çıkış kodu: $STATUS)."
fi
exit $STATUS


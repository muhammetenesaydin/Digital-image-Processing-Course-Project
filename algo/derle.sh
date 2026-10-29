#!/bin/bash
# Algo C++ projesini container içinde derler.
echo ">>> [ALGO] C++ projesi derleniyor..."
docker exec -it rover_sim bash -ic '
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd ~/algo
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
'
STATUS=$?
if [ $STATUS -eq 0 ]; then
    echo ">>> [BAŞARILI] Algo düğümü derlendi: ~/algo/build/waypoint_follower_node"
else
    echo ">>> [HATA] Derleme başarısız oldu (çıkış kodu: $STATUS)."
fi
exit $STATUS


#!/bin/bash
# ZED Kamera görüntüsünü pencerede izlemek için rqt_image_view başlatır.
exec docker exec -it -e DISPLAY="${DISPLAY:-:1}" rover_sim bash -ic '
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
exec ros2 run rqt_image_view rqt_image_view /camera/image_raw
'


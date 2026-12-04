#!/bin/bash
# IHM PC : compile et lance l'IHM finale
# Usage : cd host && ./start.sh
cd "$(dirname "$0")"

# "conda activate" ne marche dans un script qu'après avoir chargé conda
source "$(conda info --base)/etc/profile.d/conda.sh"
conda activate E021_3_6

colcon build --packages-select pyqt_rcv_cam_ihm_ros2
. install/setup.bash
ros2 run pyqt_rcv_cam_ihm_ros2 rcv_cam_ihm

#!/bin/bash
# Raspberry Pi : compile et lance tsi (caméra classique / barycentre selon l'IHM)
# Usage : cd rpi && ./start.sh
cd "$(dirname "$0")"

colcon build --packages-select tsi
. install/setup.bash
ros2 run tsi tsi V

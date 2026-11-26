#!/bin/bash
cd $HOME/tb3_yolo
source install/setup.bash
source robot_num.sh
ros2 launch tb3_yolo_bringup localize.launch.py
#!/bin/bash
cd $HOME/tb3_yolo
source install/setup.bash
source robot_num.sh
# $2: img prefix. Defaults to "img".
# $3: start from number. Defaults to "001".
ros2 run tb3_yolo_camera tb3_yolo_capture $2 $3
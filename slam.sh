#!/bin/bash
cd $HOME/tb3_yolo
source install/setup.bash
source robot_num.sh
export TURTLEBOT3_MODEL=burger 
ros2 launch tb3_yolo_bringup slam.launch.py resolution:=0.02
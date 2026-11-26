#!/bin/bash
cd $HOME/tb3_yolo
source robot_num.sh 
ros2 run nav2_map_server map_saver_cli -f $HOME/tb3_yolo/src/tb3_yolo_bringup/maps/map
colcon build --symlink-install
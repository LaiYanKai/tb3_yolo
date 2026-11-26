#!/bin/bash
cd $HOME/tb3_yolo
source robot_num.sh
export TURTLEBOT3_MODEL=burger 
ROS_DOMAIN_ID=23 ros2 run turtlebot3_teleop teleop_keyboard
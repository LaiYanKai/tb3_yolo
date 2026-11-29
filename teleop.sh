#!/bin/bash
WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source params.sh

export TURTLEBOT3_MODEL=burger 
ros2 run turtlebot3_teleop teleop_keyboard
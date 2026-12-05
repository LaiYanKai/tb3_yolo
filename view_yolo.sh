#!/bin/bash
WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source install/setup.bash
source params.sh

ros2 run tb3_yolo_camera viewer --ros-args -p topic:=/yolo/image/compressed -p window:=view_yolo
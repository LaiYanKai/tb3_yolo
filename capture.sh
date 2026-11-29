#!/bin/bash
WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source install/setup.bash
source params.sh

# $2: img prefix. Defaults to "img".
# $3: start from number. Defaults to "001".
ros2 run tb3_yolo_camera tb3_yolo_capture $2 $3
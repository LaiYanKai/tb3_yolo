#!/bin/bash
WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source install/setup.bash
source params.sh

IMG_PREFIX=$1
if [[ -z "$IMG_PREFIX" ]]; then
    IMG_PREFIX="img"
fi

declare -i IMG_NUMBER=${2#0}
if [[ -z "$IMG_NUMBER" ]]; then
    IMG_NUMBER=1
fi

# $1: img prefix. Defaults to "img".
# $2: start from number. Defaults to "001".
ros2 run tb3_yolo_camera capture --ros-args -p img_prefix:=$IMG_PREFIX -p img_number:=$IMG_NUMBER
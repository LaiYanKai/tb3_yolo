#!/bin/bash
set -eo pipefail

WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source params.sh

SOURCE=$WORKSPACE/best.pt
DEST=robot@$ROBOT_IP:/home/robot/tb3_yolo_rbt/best.pt

sshpass -p $1 scp -o StrictHostKeyChecking=no $SOURCE $DEST
echo "Uploaded YOLO Model"
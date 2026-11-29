#!/bin/bash
set -eo pipefail

WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source params.sh
IP=192.168.68.1$ROS_DOMAIN_ID

SOURCE=$WORKSPACE/best.pt
DEST=robot@$IP:/home/robot/tb3_yolo_rbt/best.pt

sshpass -p $1 scp -o StrictHostKeyChecking=no $SOURCE $DEST
echo "Uploaded YOLO Model"
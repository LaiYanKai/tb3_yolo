#!/bin/bash
set -eo pipefail

WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source params.sh
IP=192.168.68.1$ROS_DOMAIN_ID

SOURCE_DIR=$WORKSPACE/tasks/*.py
DEST_INSTALL_DIR=robot@$IP:/home/robot/tb3_yolo_rbt/install/tb3_yolo_tasks/lib/python3.12/site-packages/tb3_yolo_tasks/
DEST_SRC_DIR=robot@$IP:/home/robot/tb3_yolo_rbt/src/tb3_yolo_tasks/tb3_yolo_tasks/

# cd $SOURCE_DIR
sshpass -p $1 rsync -a --inplace $SOURCE_DIR $DEST_INSTALL_DIR
echo "Uploaded to install directory."
sshpass -p $1 rsync -a --inplace $SOURCE_DIR $DEST_SRC_DIR # not actually in place?
echo "Uploaded to src directory."
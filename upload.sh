source robot_num.sh
IP=192.168.68.1$ROS_DOMAIN_ID

FILEPATH=tb3_yolo/src/tb3_yolo_tasks/tb3_yolo_tasks/behavior.py
SOURCE=$HOME/$FILEPATH
DEST=robot@$IP:/home/robot/$FILEPATH
sshpass -p $1 scp -o StrictHostKeyChecking=no $SOURCE $DEST
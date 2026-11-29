#!/bin/bash
WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE

source params.sh

sshpass -p $1 ssh -o StrictHostKeyChecking=no robot@192.168.68.1$ROS_DOMAIN_ID
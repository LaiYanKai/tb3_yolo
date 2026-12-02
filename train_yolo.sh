#!/bin/bash
WORKSPACE=$( cd -- "$( dirname -- "${BASH_SOURCE[0]}" )" &> /dev/null && pwd )
cd $WORKSPACE/train_yolo

# remove the cache
rm -rf datasets/yolo_workshop/labels.cache # delete cache to refresh the labels.
rm -rf $HOME/.config/Ultralytics/settings.json # delete the global json in case the path is unexpectedly wrong in the code.

# run the training
python3 train_yolo.py
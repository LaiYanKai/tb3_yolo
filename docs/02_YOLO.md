2&emsp;You Only Look Once (YOLO): Pre-trained Object Detection Model
==============

***2026 TurtleBot3 YOLO Workshop***

**&copy; Lai Yan Kai, National University of Singapore**

*Training a new object detection head from a pre-trained convolutional neural network. Leverage transfer learning to quickly learn how to identify new objects.*

# Table of Contents

[1&emsp;Background](#1background)

[2&emsp;Identify Three Object Classes](#2identify-three-object-classes)

[3&emsp;Take Pictures with Robot](#3take-pictures-with-robot)

&emsp;[3.1&emsp;Bringup and View Camera Feed](#31bringup-and-view-camera-feed)

&emsp;[3.2&emsp;Capture Images](#32capture-images)

[4&emsp;Annotate the Dataset](#4annotate-the-dataset)

[5&emsp;Train the YOLO Model](#5train-the-yolo-model)

[6emsp;Transfer Trained Model to Robot](#6transfer-trained-model-to-robot)

[7emsp;Test the Trained Model](#7test-the-trained-model)

# 1&emsp;Background

<!-- ![](img/rb0200.png) -->

YOLOv26 (`yolo26n.pt`) is an object identification model that is able to detect objects in images and videos. Objects that it has learnt to identify will be marked by bounding box in the images and videos.

YOLOv26 is a *pre-trained model*, meaning it has already been trained on a dataset. The dataset is the COCO dataset, which contains 80 different kinds (also called *classes* or *labels*) of objects. The full list of 80 classes are [located here](https://github.com/levan92/coco-classes-mapping/blob/master/coco80.names). 

The advantage of a pre-trained model is that it can be used to learn how to identify new classes quickly, instead of needing to spend a lot of time to train from scratch. This is because pre-trained models already contain *weights* on how to identify objects efficiently. These weights can be thought of as memory, for example, to identifying unique features of an object, and how to piece the information together to identify the class of an object. 

So if we want to learn about new classes of objects, we take advantage of this memory to learn how to quickly identify the new objects. We put a simple neural network called a *classification head* at the end of the pre-trained network, which contains new weights to be trained. Since the pre-trained model already contains weights on how to identify features, the primary task is to just to tune these new weights. There are typically much less weights in the head than in the pre-trained body, so learning is typically much faster than starting from scratch.

# 2&emsp;Identify Three Object Classes

In this workshop we will try to train the new classification head on 3 new objects. Since this workshop is rather time-constrained, we will need to choose objects that are easily identifiable. To learn how to identify these objects, we will need to take many pictures of the objects from different perspectives, and annotate (label) the pictures.

Each object will be placed in one of three positions in the maze, so it makes sense to choose objects that look very different from the surroundings at these positions. We can even take pictures of the objects when they are placed at these positions. 

1. Keeping in mind these constraints, every member in the team should propose one object that is available to them right now or in the workshop.

2. Assign a integer, **starting from zero**, for each object. For the chosen objects `lotion`, `powder`, `clock`, we can assign it like this:

    | | |
    |-|-|
    | Class 0: | Lotion |
    | Class 1: | Powder |
    | Class 2: | Clock |


# 3&emsp;Take Pictures with Robot

This section assumes that you have the terminals **CmpA**, **CmpB**, **RbtA**, **RbtB**. 
- **CmpA** and **CmpB** are located in the `tb3_yolo` directory on the PC.
- **RbtA** and **RbtB** are already logged onto (via SSH) the robot, and in the `tb3_yolo_rbt` directory.
- The value assigned to `ROS_DOMAIN_ID` in `params.sh` matches the robot (hostname) number.

## 3.1&emsp;Bringup and View Camera Feed

1. Stop all running operations on all terminals by sending `Ctrl+C`.

2. Ensure that the robot is plugged into the DC power jack to prevent unnecessary battery draining.

3. On **RbtA**, bring up the sensors by running

    ```bash
    ./robot.sh
    ```

4. On **CmpA**, bring up the camera feed by running

    ```bash
    ./view_cam.sh
    ```

5. Wait for several seconds for the feed from `view_cam.sh` to show up. If the feed still does not show up after 20s, `Ctrl+C` on both terminals, and restart the `.sh` scripts. If the problem still persists, please request help from the teaching assistants.

6. After the camera feed shows up, make sure that the feed is real-time by pointing the camera around the room. As the camera is fixed to the front of the robot, move the robot manually in order to point the camera.

## 3.2&emsp;Capture Images

1. We assume that terminal **RbtA** has `robot.sh` running, while terminal **CmpA** has `view_cam.sh` running.

2. Prepare the 3 objects at the locations where you want to take pictures with.

3. Once ready, plug in the battery into the robot, *then* unplug the DC jack from the robot, and bring the robot to the location where you want to capture images.

4. In terminal **CmpB**, run the script to take pictures. 

    This script stores the images into the `train_yolo/datasets/yolo_workshop/images` folder. 

    ```bash
    ./capture.sh
    ```

5. Press `SPACE` to take a picture of a chosen object. The first image is `img001.jpg` and increments by 1 everytime a picture is taken. 

    If the script fails later, which is fairly likely if you press `SPACE` too frequently, you may re-run `capture.sh` from the last image count. To re-run from the last image count, run `./capture.sh img 034` if the last image take is `img033.jpg`. Please keep in mind that the script overwrites all images with the same name, and starts from `img001.jpg` by default.

6. Proceed to take **50 images of each object** from varying perspectives to a total of 150 images. We vary the perspective so that the trained model is more robust and can identify the pictures more easily. The following are some ways to vary the perspectives:

    - Point the robot at a different angle so that the object does not appear in the center of the captured image.
    - Move the robot between 0.2m to 0.4m away from the object so the object is not always the same size in the captured image.
    - Move the object out of the image frame slightly so that at least half but not all of the object can be seen.
    - Rotate the object so that the silhouette and surface changes in the captured image.
    - For some images, multiple objects should be visible.

7. `Ctrt+C` in all three terminals when you are done.

8. Shutdown the robot from either **RbtA** or **RbtB** with:

    ```bash
    sudo shutdown now
    ```

9. When the LED on the Raspberry Pi turns red, flip the switch on the OpenCR board to turn off the robot completely.

10. Remove the battery and charge it.

# 4&emsp;Annotate the Dataset

1. Open a web browser and go to https://www.makesense.ai/. 

2. Click `Get Started` on the bottom right.

    ![](img/ms_get_started.png)

3. Click on `Drop images or ... Click here to select them` to upload all the images from the `~/tb3_yolo/train_yolo/datasets/yolo_workshop/images` directory. Wait for several seconds for the images to be transferred.

    ![](img/ms_drop_img.png)

4. The box should subsequently show about 150 images loaded (depends on how many you took). Click `Object Detection` to begin.

    ![](img/ms_img_uploaded.png)

5. Click on the `Your label list is empty` to create a label for each of the image class. Suppose the classes are the same as above.

    ![](img/ms_labels.png)

    - The first class should correspond to class `0` chosen earlier, which is `lotion` in this example.
    - The second class should correspond to class `1`, which is `powder` in this example.
    - The third class should correspond to class `2`, which is `clock` in this example.

6. Click `Start project`.

    ![](img/ms_labels2.png)
    

7. Begin to spend about half an hour annotating, by drawing **rectangular** (the default) bounding boxes across the object in every image. Ensure that the correct label is chosen. Multiple objects in the same image should be annotated. Every team member should take turns labelling 50 images.

    ![](img/ms_ann.png)

8. Once the labelling is complete, click `Actions` on the top left, and click `Export Annotations`.

    ![](img/ms_actions.png)

9. Select `A .zip package containing files in YOLO format`.

    ![](img/ms_export.png)

10. Click `Export`.

11. Download the `.zip` file, and extract all the `.txt` annotation files into the `~/tb3_yolo/train_yolo/datasets/yolo_workshop/labels/` directory which is adjacent to the `images` directory.

    ![](img/ms_path.png)

12. Once extracted, double check that the `.txt` files have the correct class numbers. Each `.txt` file of the corresponding image will have the following format:

    ```
    class_number  x_center  y_center  width  height
    ```

# 5&emsp;Train the YOLO Model

1. With the images and labels in place, edit the `.yaml` configuration file for training the dataset. You may open from either the file explorer in VSCode, or from the terminal into VSCode using

    ```bash
    code ~/tb3_yolo/train_yolo/datasets.yaml
    ```

2. Look for `names` in the `yaml` file. The class numbers and class labels should correspond to the ones that were used during the annotation. From the example above, they are:

    ```yaml
    # ...

    # Classes
    names:
        0: lotion
        1: powder
        2: clock
    ```

3. Save `datasets.yaml` with `CTRL+S`.

4. In **CmpA**, run the following script to train the pre-trained model with the new classification head:

    ```bash
    ./train_yolo.sh
    ```

    Wait for about an hour. Have lunch, and we'll see you again after the tour.

# 6&emsp;Transfer Trained Model to Robot
1. Once the model has been trained, locate the best model using `Files`. Navigate to `~/tb3_yolo/train_yolo/runs/detect`.

2. Pick the most recent run. The most recent run should be contained in the `train-#` folder where `#` is the largest number. If you can't find the folder, then it is just `train`. Open this folder.

3. Navigate to `weights`, and pick the best model `best.pt`. If the most recent folder is `train`, the full path should be `~/tb3_yolo/train_yolo/runs/detect/train/weights/best.pt`.

4. Copy the `best.pt` with `Ctrl+C`.

5. Navigate upwards to the workspace folder `~/tb3_yolo`.

6. Then paste and *overwrite* `best.pt` with `Ctrl+V`.

7. Turn on the robot, and wait for about a minute for the robot to show up. In terminal **RbtA**, run:

    ```bash
    ./ping.sh
    ```
    
    Once the robot has logged into the WiFi, there should be a responses in the pings in milliseconds.

8. Once the robot can be pinged, `Ctrl+C` to stop `ping.sh`.

9. In terminal **CmpA**, run the followng to upload the YOLO model into the robot, by replacing `<password>` with the robot password.

    ```bash
    ./upload_yolo.sh <password>
    ```

10. When successful, only `Uploaded YOLO Model` should be shown.

# 7&emsp;Test the Trained Model

1. This section assumes that the robot has already been switched on, but not logged into.

2. Log in to the robot via SSH on both terminals **RbtA** and **RbtB**:

    ```bash
    ./ssh.sh <password>
    ```

3. On terminal **RbtA**, bring up the sensors with:

    ```bash
    ./robot.sh
    ```

4. On terminal **RbtB**, test the YOLO model with

    ```bash
    ./yolo.sh
    ```

    Wait for a few seconds for the output indicating that the `best.pt` is being loaded.

5. On terminal **CmpA**, view the output for your model with:

    ```bash
    ./view_yolo.sh
    ```
    
    Wait for around 10 seconds for the camera feed with YOLO boxes to appear. If the feed does not appear in 20s, refer to the [troubleshooting guide](04_Troubleshooting.md).

    ![](img/yolo1.png)
    ![](img/yolo2.png)
    ![](img/yolo3.png)
    ![](img/yolo4.png)
    ![](img/yolo5.png)


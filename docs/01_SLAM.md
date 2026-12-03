01&emsp;Simultaneous Localization and Mapping (SLAM)
==============

***2026 TurtleBot3 YOLO Workshop***

**&copy; Lai Yan Kai, National University of Singapore**

*Map an unknown static environment for subsequent navigation tasks.*

# Table of Contents

<!-- [1&emsp;Background](#1background) -->

# 1&emsp;Background

<!-- ![](img/rb0200.png) -->
## 1.1&emsp;Modified Turtlebot 3

The Turtlebot3 burger used in this workshop is modifed to have the following hardware:
- Raspberry Pi 5, 8GB.
- Raspberry Pi Camera V3.
- RPLiDAR C1.
- BE200 WiFi 7 chip.

Typically, heavy algorithmic computation occurs on the PC, while the robot transmits sensor information to the PC. These algorithms include SLAM, path planning, localization or object detection tasks.

However, because of the modifications, the computations are shifted to the robot instead of the PC. This is to allow the robot to run autonomously in case the WiFi network becomes congested when too many robots connect to it.

## 1.2&emsp;SLAM

When deploying robots, we typically map out the environment where the robot operates in first, before perform the tasks later with the map. Consider a robot floor cleaner. There is always an initial setup to map out the space for cleaning, before the cleaning itself can occur. 

This mapping is only done once, since the space is static does not usually change. Furniture stays where they are, and the walls do not move. Having this static information allows the robot find its position in the space at all times using localization algorithms. Even if there are dynamic moving  obstacles, as long as a large part of what the robot detects is the static surroundings, the robot would still be able to find a good estimate of where it is.

Localization is usually done by LiDAR sensors.

# 2&emsp;Setup Terminals

We will setup the terminals as shown, in a $2\times2$ layout. From the top-left in clockwise direction, let's call the terminals **RbtA**, **RbtB**, **CmpB**, and **CmpA**.

|||
|-|-|
| **RbtA** | **RbtB** |
| **CmpA** | **CmpB** |


1. On the computer, press `Ctrl+Alt+T` to start a terminal.

2. Press `Ctrl+Shift+O` to open a new terminal to the bottom.

3. Press `Ctrl+Shift+E` to open a new terminal on the bottom right, so there are two terminals at the bottom.

4. Click the terminal above, or press `Ctrl+Tab`, and press `Ctrl+Shift+E` to open a new terminal on the top right.

5. You may reorganize the terminals by dragging the red bars on each terminal.

6. You should notice that all terminals are in the `~/tb3_yolo` directory (look at the bottom left on each terminal).

The two terminals on the top are meant for the robot, while the two terminals at the bottom are meant for the computer.

# 2&emsp;Configure Robot Number in `params.sh` 

Here we will launch the code editor (VSCode) and configure the robot number. The robot number must be configured so that the PC can communicate with the robot.

1. In terminal **CmpA**, launch Visual Studio Code (VSCode) with:

    ```bash
    code .
    ```

2. In VSCode, open `params.sh`, and change the robot number to the number on your robot. Save with `Ctrl+S` when done.

# 3&emsp;Switch On Robot

Follow the steps below to turn on the robot:

1. Plug the DC jack into the robot's OpenCR board, at the lower platform.

2. Switch on the robot by flipping the switch beside the DC jack.

3. A melody should play, and the LED on the Raspberry Pi 5 on the upper platform should turn green.

# 4&emsp;SSH into Robot

We will SSH into the robots on the terminals **RbtA** and **RbtB**. This will allows us to interact with the robot wirelessly via WiFi.

1. Ensure that the robot has already been switched on.

2. In terminal **RbtA**, ping the robot to see if both the PC and robot are on the network:

    ```bash
    ./ping.sh 
    ```

3. In terminal **RbtA**, run the following command after replacing `<password>` in the code below with the robot password:

    ```bash
    ./ssh.sh <password>
    ```

4. Repeat the previous step for terminal **RbtB**, so that both **RbtA** and **RbtB** are now logged into the robot.

5. In both terminals **RbtA** and **RbtB**, the terminals should be in the directory `~/tb3_yolo_rbt/`.


# 5&emsp;Bringup the Robot

Bringing up means enabling all the motors and sensors on the robot. This allows us to run algorithms that use the sensor data and move the robot. In order to do so, we must already have logged in to the robot via SSH.

1. Ensure that the terminal **RbtA** is already logged in to the robot from the previous section (i.e. in the `~/tb3_yolo_rbt` folder after running `ssh.sh`).

2. Before running the command in the next step, **place the robot on a flat platform and do not touch the robot**. This is because the command will calibrate the gyro sensor in the inertial measurement unit at the start.

3. Run `./robot.sh`. If successful, you should see:

    - A whole list of screen resolutions `###x###` from the `camera_ros` node.

    - `Start` from the `rplidar_ros` node.

    - After a few seconds, two `Run!` messages from the `turtlebot_node`.

3. We can see if communication to the PC is working by running the following command in terminal **CmpA**.

    ```bash
    ./view_cam.sh
    ```

    Wait for about 10 seconds for the camera feed to show up. `Ctrl+C` terminal **CmpA** when done. Do not `Ctrl+C` the `robot.sh` from terminal **RbtA**.

If the feed does not show up after several seconds:
        
- Restart `robot.sh` in terminal **RbtA** and `view_cam.sh` in terminal **CmpA**.

- If still not working, reboot the robot by sending `sudo reboot`, then re-login into the robot in **RbtA**. Run `robot.sh` again once logged in. Then, rerun `view_cam.sh` in terminal **CmpA**.

- If still not working, seek help from the teaching assistants.

# 6&emsp;Teleoperate the Robot

Teleoperate means to use move the robot remotely. We will use `WASDX` keys to move the robot.

1. Ensure that `robot.sh` is running in terminal **RbtA**, which is logged into the robot.

2. In terminal **CmpA**, run the teleoperation with:

    ```bash
    ./teleop.sh
    ```

3. Ensure that terminal **CmpA** is focused while running the teleoperation. Otherwise, and keys you press will not have any effect.

    - Press `W` to increment the forward linear velocity by 0.1 m/s.

    - Press `X` to decrement the forward linear velocity by 0.1 m/s.

    - Press `D` to increment the angular velocity by 0.1 rad/s. (i.e. turn faster to the right).

    - Press `A` to decrement the angular velocity by 0.1 rand/s. (i.e. turn faster to the left).

    - Press `S` to stop.


Again, if you fail to reach any of the steps,

- Restart all running scripts int he terminal.

- If still not working, reboot the robot by sending `sudo reboot`, then re-login into the robot in **RbtA** and **RbtB**. Then, repeat running the scripts.

- If still not working, seek help from the teaching assistants.

# 7&emsp;Map the Playing field with SLAM 

We will now begin mapping the playing field with SLAM. This is to create a map that the robot will use subsequently for the main task.

1. `Ctrl+C` all running scripts in all four terminals.

2. Plug in the battery into the robot.

3. Ensure that the battery is already pluggined in, and remove the DC jack from the robot.

4. Place the robot at the starting point of the playing field.

5. Bringup the sensors in terminal **RbtA**:

    ```bash
    ./robot.sh
    ```

6. Run the SLAM algorithm from the PC in terminal **CmpB**.

    ```bash
    ./slam.sh
    ```

7. Run the teleoperation in terminal **CmpA**.

    ```bash
    ./teleop.sh
    ```

8. Begin to teleoperate and create a map of the playing field. The map does not need to be perfect, most of the corners just needs to be visible.

9. Once the map is formed, save the map into the robot in terminal **RbtB** with:

    ```bash
    ./save_map.sh
    ```

    If there is an error saying that the `map` topic cannot be subscribed, please approach the teaching assistant.

Again, if you fail to reach any of the steps,

- Restart all running scripts int he terminal.

- If still not working, reboot the robot by sending `sudo reboot`, then re-login into the robot in **RbtA** and **RbtB**. Then, repeat running the scripts.

- If still not working, seek help from the teaching assistants.

# 8&emsp;Turning off the Robot
1. In a terminal of the robot (the robot's username can be seen on the bottom-left of the terminal), run the following command:
  ```bash
  sudo shutdown now
  ```
2. Wait for about 5 seconds, and until the Raspberry Pi's LED has turned red and stopped blinking.
3. Flick the switch on the OpenCR board to the left.
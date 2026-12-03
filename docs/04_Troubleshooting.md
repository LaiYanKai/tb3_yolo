4&emsp;Troubleshooting Guide
==============

***2026 TurtleBot3 YOLO Workshop***

**&copy; Lai Yan Kai, National University of Singapore**

# Table of Contents

[1&emsp;Robot Not Behaving](#1robot-not-behaving)

[2&emsp;Shutting Down the Robot](#2shutting-down-the-robot)

# 1&emsp;Robot Not Behaving

1. Interrupt all operations in all terminals using `Ctrl+C`.

2. Re-run all operations you want to urn in all terminals, first starting with `robot.sh`.

3. If still not working, check if all sensors are brought up properly in the output of the terminal running `robot.sh`. If all sensors are working, you should see:

    - A whole list of screen resolutions `###x###` from the `camera_ros` node.

    - `Start` from the `rplidar_ros` node.

    - After a few seconds, two `Run!` messages from the `turtlebot_node`.

4. If still not working, reboot the robot:

    1. In either terminals **RbtA** or **RbtB** run:

        ```bash
        sudo reboot
        ```

    2. The SSH connection to the robot should disconnect. While waiting, run `ping.sh` and wait for the ping to return:

        ```bash
        ./ping.sh
        ```
    
    3. Once the ping returns, run the following on the **RbtA** and **RbtB** terminals to log back into the robot:

        ```bash
        ./ssh.sh <password>
        ```
    
    4. Once logged in, bring up the sensors in terminal **RbtA**:

        ```bash
        ./robot.sh
        ```

    5.  Repeat step 3. If step 3 fails again, please approach the teaching assistants.




# 2&emsp;Shutting Down the Robot

To swtich off the robot, turn off the Raspberry Pi first, before flipping the switch on the OpenCR board.

1. Either press the small white button beside Raspberry Pi's LED, or in either terminal **RbtA** or **RbtB**, run the following command:
  
  ```bash
  sudo shutdown now
  ```

2. Wait for about 5 seconds, and until the Raspberry Pi's LED has turned red and stopped blinking.

3. Flip the switch on the OpenCR board to the left.
# rx200_moveit

ROS2 project for controlling the Interbotix RX200 robot using MoveIt, a GUI and an Intel RealSense D415 camera. The cube localization node processes point cloud data to detect the red, yellow and blue cubes and calculate their positions in the robot's base frame. These positions are sent to the action client, which performs the stacking sequence in the order specified by the user through the GUI.

## Build

From the project workspace folder, source the ROS2 and Interbotix workspaces if needed, then run:

```bash
colcon build --symlink-install
source install/setup.bash
```

## Run

The launch file starts all the required nodes together with Interbotix, MoveIt, the RealSense camera and RViz.

**Fake hardware:**

```bash
ros2 launch robot_control robot.launch.py hardware_type:=fake
```

**Actual robot:**

```bash
ros2 launch robot_control robot.launch.py hardware_type:=actual
```

## Usage

Once the GUI opens, the user can choose between manual pick and place or automatic block stacking. Only one mode can be used at a time.

### Automatic Block Stacking

Place the three coloured cubes on a flat surface in front of the robot, within its reachable workspace.

- **Demo sequence (RYB):** click this button to stack the cubes in the order red, yellow and blue.
- **Stack blocks:** enter the desired stacking order using R for red, Y for yellow and B for blue, then click **Stack blocks**.

For example, entering `BYR` will stack the blue cube at the bottom, followed by the yellow cube and the red cube at the top.

The robot moves to an observation position to detect the cubes before performing the stacking sequence. The detected cube centres can be visualized in RViz.

### Manual Pick and Place

Enter the X, Y and Z coordinates of the pick and place points in metres, relative to the robot's base frame, then click **Send to robot**.

The GUI displays status updates during execution. A new request can be sent after the sequence has finished without restarting the nodes.

## Limits

The cubes must be placed within the robot's reachable workspace. The accuracy of cube detection depends on lighting conditions and camera calibration.

## Team Members

- Kayla (Kian) Curran Mahon
- Léna Isabel Estelle Dubois
- Caelan Pol Chaney Ó Raghaill

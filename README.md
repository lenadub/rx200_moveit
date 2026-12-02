# rx200_moveit

ROS 2 project for locating coloured cubes with an eye-in-hand camera and stacking them with an Interbotix RX200 and MoveIt.

## Build and launch

Source the ROS 2 Humble and Interbotix workspaces, then run:

```bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_control robot.launch.py hardware_type:=fake
```

The launch starts MoveIt, cube localization, and the action client. Supply an RGB point cloud on `/pc_filter/pointcloud/objects` from the camera and filter or a recording. The cloud must have timestamped TF to `rx200/base_link`. Fake hardware simulates the arm interface, so it still needs a point cloud source.

## Stack cubes

Set the known stack location and measured cube height in metres. Replace the example values with the values for your setup.

```bash
ros2 param set /action_client stack_xyz '[0.30, 0.15, 0.0]'
ros2 param set /action_client cube_height 0.04
ros2 topic pub --once /stack_order std_msgs/msg/String "{data: 'red yellow blue'}"
```

The order runs from the bottom of the stack to the top. The action client moves to an observation pose, waits for the current colour, and reports progress on `/robot_status`.

## Team Members

- Kian Anthony Curran Mahon
- Léna Isabel Estelle Dubois
- Caelan Pol Chaney Ó Raghaill

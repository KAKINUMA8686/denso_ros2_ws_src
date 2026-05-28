# DENSO Arm Position Control Package

This ROS 2 package provides a node to control the DENSO VS-060 robot arm's end-effector position using MoveIt 2.

## Features

- Subscribes to `/position` topic (geometry_msgs::msg::PoseStamped)
- Plans and executes motion to move the arm to the specified pose
- Uses MoveIt 2 for motion planning and execution

## Dependencies

- ROS 2 Humble
- MoveIt 2
- DENSO robot drivers (denso_robot_core_interfaces)

## Building

```bash
cd /path/to/your/workspace
colcon build --symlink-install --packages-select denso_arm_position_control
```

## Running

1. Launch the DENSO robot and MoveIt setup (e.g., using denso_robot_bringup)
2. Run the position control node:

```bash
ros2 run denso_arm_position_control arm_position_control_node
```

Or using the launch file:

```bash
ros2 launch denso_arm_position_control arm_position_control.launch.py
```

3. Publish poses to `/position` topic:

```bash
ros2 topic pub /position geometry_msgs/msg/PoseStamped "header:
  stamp:
    sec: 0
    nanosec: 0
  frame_id: 'world'
pose:
  position:
    x: 0.5
    y: 0.0
    z: 0.5
  orientation:
    x: 0.0
    y: 0.0
    z: 0.0
    w: 1.0"
```

## Notes

- Ensure MoveIt is properly configured for the VS-060 robot
- The node uses the "arm" planning group
- Planning may fail if the target pose is unreachable
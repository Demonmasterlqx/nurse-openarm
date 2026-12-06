# OpenArm Bringup

This workspace keeps the upstream controllers in this package for hardware diagnostics. Production launches use `openarm_mit_bringup`, where each arm’s Joint Trajectory Controller feeds the chained MIT controller and each gripper has a dedicated controller. [Production bringup](../../openarm_mit_bringup/README.md)

## Diagnostic bringup

Launch the OpenArm on fake hardware:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py
```

Launch the OpenArm on real hardware:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py use_fake_hardware:=false
```

## Launch Files

- `openarm.bimanual.launch.py` - Dual arm configuration

## Key Parameters

- `use_fake_hardware` - Use fake hardware instead of real hardware (default: true)
- `right_can_interface` - CAN interface to use for the right arm (default: can0)
- `left_can_interface` - CAN interface to use for the left arm (default: can1)
- `can_fd` - Use CAN-FD. Set to `false` for CAN 2.0 (default: true)
- `robot_controller` - Controller type: `joint_trajectory_controller` (default) or `forward_position_controller`
- `rviz` - Show the vehicle model in RViz (default: true)
- `arm_prefix` - Namespace for the robot's nodes and topics, for example `leader` (default: empty, no namespace)

## What Gets Launched

- Robot state publisher
- Controller manager with ros2_control
- Joint state broadcaster
- Robot controller (joint trajectory or forward position)
- Gripper controller
- RViz2 visualization

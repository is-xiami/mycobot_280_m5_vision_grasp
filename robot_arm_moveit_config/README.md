# robot_arm_moveit_config

MoveIt 2 configuration for the robot_arm Gazebo simulation, generated with
ros2 pkg create (ament_cmake), Apache-2.0. Runtime dependencies are explicit
exec_depend entries in package.xml; no CMake compile dependency on the
Python moveit_configs_utils module is needed.

## Launch

In a sourced ROS 2 Jazzy shell from the workspace root:

    colcon build --packages-select robot_arm robot_arm_moveit_config
    source install/setup.bash
    ros2 launch robot_arm gazebo.launch.py

In another sourced shell:

    ros2 launch robot_arm_moveit_config move_group.launch.py

Wait for the original Gazebo startup trajectory to settle before sending
a new execution goal. The arm planning tip is gripper_tcp, the nominal midpoint of the inner
finger pads at gripper_controller=0. The frame is owned by the gripper
xacro. Opening-dependent center offsets are documented in
configs/tool_frames.yaml and the project docs/GRIPPER_TCP.md. Gripper commands
currently use /gripper_position_controller/commands rather than a MoveIt
gripper action.

## Tested shutdown compatibility

The installed MoveIt 2.12.4 exhibited a plugin-teardown crash after motion
completed. The launch uses process-local LD_PRELOAD to retain the seven
configured plugin libraries until exit, preserving existing preload entries.
This is enabled by default only for the tested 2.12.4 manifest version.
It does not replace the installed executable or libraries. Disable with:

    ros2 launch robot_arm_moveit_config move_group.launch.py retain_plugin_libraries:=false

Library package/name mappings are in config/plugin_lifetime.yaml.
Full motion, sensor and clean-shutdown evidence is recorded in the project
docs/PHASE0_ACCEPTANCE.md. Other versions default to no compatibility guard.

## Model assumptions

The robot description uses physically valid, uniform convex-envelope
inertia estimates with retained legacy mass assumptions. They are not
calibrated hardware parameters. Camera physical mass and grasp-center
calibration remain unresolved. See the project audit before hardware use.

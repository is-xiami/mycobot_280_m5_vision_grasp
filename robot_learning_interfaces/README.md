# robot_learning_interfaces — Phase 1

ROS 2 Jazzy package generated with ros2 pkg create, ament_python,
Apache-2.0. Provides synchronized RGB-D, nearby joint states and
timestamped g_base -> camera / gripper_tcp transforms.

## Launch

Build from robotarm_ws:

    source /opt/ros/jazzy/setup.bash
    colcon build --packages-select robot_arm robot_learning_interfaces
    source install/setup.bash
    ros2 launch robot_arm gazebo.launch.py

In a second sourced terminal:

    ros2 launch robot_learning_interfaces observation.launch.py

Sensor settings live in robot_arm/configs/camera_config.yaml. Restart the
simulation after changing sensor resolution, FOV, clipping or update rate.
Interface topic names, frames and temporal tolerances live in
config/observation.yaml. Existing camera topic names are preserved.

## Observation contract

ObservationNode.latest_observation contains the accepted RGB message,
depth_m float32 array (invalid/zero/nonfinite pixels become NaN),
CameraInfo, nearest JointState and metadata. This is an in-process API,
not a cross-process image transport; raw ROS image topics remain available.

The metadata topic /robot/observation_metadata publishes std_msgs/String
JSON with image timestamp, RGB/depth/info time spread, signed nearest-state
time difference, base-frame camera and TCP poses, image size, finite-depth
fraction, median metric depth and named joint state vectors.
It does not serialize raw image arrays, record a dataset or define the
Phase 3 policy/action schema.

The health topic /robot/observation_status publishes cumulative received,
synchronized, accepted and rejected counts, pending queue size, maximum
timestamp differences and time since the last accepted observation.
BEST_EFFORT sensor QoS is used. Times are ROS/simulation timestamps for
association; queue deadlines and health timers use a steady wall clock.

RGB/depth/CameraInfo are associated with message_filters within 20 ms.
The nearest buffered JointState must be within 50 ms (no interpolation).
TF is requested at the RGB timestamp, never substituted with latest TF.
A tuple waits up to 2 wall seconds for TF/state to arrive without blocking
the callback executor. The pending queue is bounded at 30 tuples.
Malformed images, invalid intrinsics, nonfinite joint state or a depth
image with no positive finite pixel are rejected and counted. Empty depth
may occur during startup or when the camera sees no surface in range;
it does not by itself imply a synchronization failure.

No disk recording occurs. Restart the interface with the simulator after
a complete simulated clock reset; buffered joint history is reset when
its timestamp decreases, but message_filters has its own input queues.

## Tests

    colcon test --packages-select robot_learning_interfaces
    colcon test-result --test-result-base build/robot_learning_interfaces --verbose

Data tests cover padded big-endian float depth, uint16-to-meter conversion,
invalid values, truncated payload, stale states and clock epoch changes.
Long-run simulation evidence is stored under the project work/phase1.

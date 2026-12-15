# robot_perception

ROS 2 Jazzy, ament_python, generated with ros2 pkg create. Apache-2.0.
Pure RGB-D segmentation and object geometry; simulator state is never
an input to the detector. Requires the common robot_learning_interfaces,
OpenCV, numpy, message_filters, TF and standard ROS messages.

Build robot_arm, robot_learning_interfaces and robot_perception, then source
install/setup.bash. Start Gazebo with this package's grasp_test.world via
the robot_arm gazebo.launch.py world argument. The original reference
world remains the default. Start perception.launch.py in another terminal.

The test world contains a dynamic 3 cm, 20 g red cube. It is independent
of the original static 8 cm orange reference cube. Keep the world geometry
and config/detection.yaml object_size_m consistent when changing object size.

Outputs:
- /perception/object_pose: known-cube geometric center in g_base.
  Orientation is the identity placeholder; object yaw is not estimated.
- /perception/detection: timestamp, position, visible top extents and
  quality indicators. orientation_estimated is explicitly false.
- Inherited common observation metadata/status outputs.

The algorithm uses configurable HSV masks, contour filtering, valid metric
depth, optical projection and image-timestamp TF. It identifies the upright
cube's top surface in base coordinates and offsets by half the known size.
Only sufficiently complete top faces are accepted. It is not a generic
6D pose estimator, does not use Gazebo ground truth, and has not been
validated for arbitrary tilted/occluded objects.

Tests include projection/axis convention, invalid depth, oversized red
backgrounds and partial top faces. Experimental IK/planning probes and
separate simulator evaluation logs live under the project work/phase2.
No automatic grasp execution is installed by this perception package.

# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for executor message construction."""
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject

from robot_execution.grasp_executor import box_collision_object, pose_from_plan


def test_pose_from_plan_preserves_position_and_quaternion():
    """JSON plan poses become the same geometry_msgs pose."""
    pose = pose_from_plan({
        'position_m': [0.16, -0.16, -0.007],
        'orientation_xyzw': [1.0, 0.0, 0.0, 0.0],
    })
    assert (pose.position.x, pose.position.y, pose.position.z) == (0.16, -0.16, -0.007)
    assert (pose.orientation.x, pose.orientation.y) == (1.0, 0.0)
    assert (pose.orientation.z, pose.orientation.w) == (0.0, 0.0)


def test_box_collision_object_uses_configured_shape_and_pose():
    """The table box keeps dimensions and centre from the configuration."""
    obj = box_collision_object('table', 'g_base', [1.0, 1.0, 0.03], [-0.3, 0.0, -0.045])
    assert isinstance(obj, CollisionObject)
    assert obj.id == 'table'
    assert obj.header.frame_id == 'g_base'
    assert list(obj.primitives[0].dimensions) == [1.0, 1.0, 0.03]
    pose = obj.primitive_poses[0]
    assert isinstance(pose, Pose)
    assert (pose.position.x, pose.position.y, pose.position.z) == (-0.3, 0.0, -0.045)

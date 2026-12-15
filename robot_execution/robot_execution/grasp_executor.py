# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""
Execute a grasp plan with MoveIt 2: pregrasp, approach, close, lift, place.

The node never reads simulator ground truth.  Success/failure evidence is
published as JSON on /grasp_result so that an external evaluator can compare
it against Gazebo state (evaluation only, never fed back into planning).
"""
import json
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (
    AllowedCollisionEntry, AttachedCollisionObject, CollisionObject, Constraints,
    JointConstraint, PlanningSceneComponents,
)
from moveit_msgs.srv import (
    ApplyPlanningScene, GetCartesianPath, GetMotionPlan, GetPlanningScene, GetPositionIK,
)
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64MultiArray, String

DEFAULTS = {
    'base_frame': 'g_base',
    'arm_group': 'arm',
    'eef_link': 'gripper_tcp',
    'arm_joint_names': [
        'joint2_to_joint1', 'joint3_to_joint2', 'joint4_to_joint3',
        'joint5_to_joint4', 'joint6_to_joint5', 'joint6output_to_joint6',
    ],
    'home_joint_positions': [-0.3, 0.0, 0.0, -1.2, 0.0, 0.0],
    'gripper_topic': '/gripper_position_controller/commands',
    'gripper_open_rad': 0.12,
    'gripper_close_rad': -0.33,
    'gripper_close_step_rad': 0.01,
    'gripper_step_settle_s': 0.35,
    'gripper_stall_tolerance_rad': 0.02,
    'gripper_open_settle_s': 1.5,
    'object_size_m': 0.03,
    'table_pose_m': [-0.30, 0.0, -0.045],
    'table_size_m': [1.0, 1.0, 0.03],
    'allow_base_table_contact': True,
    'velocity_scaling': 0.25,
    'acceleration_scaling': 0.25,
    'cartesian_max_step_m': 0.002,
    'cartesian_jump_threshold_rad': 0.3,
    'cartesian_speed_m_s': 0.02,
    'planning_time_s': 5.0,
    'planning_attempts': 4,
    'plan_wait_timeout_s': 15.0,
    'grasp_object_id': 'target_cube',
    'attach_link': 'gripper_tcp',
    'attach_touch_links': ['gripper_left1', 'gripper_right1'],
    'attach_pose_z_m': 0.008,
}


def box_collision_object(object_id, frame_id, dimensions, center):
    """Build an axis-aligned box for the planning scene."""
    obj = CollisionObject()
    obj.id = object_id
    obj.header.frame_id = frame_id
    obj.operation = CollisionObject.ADD
    obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=dimensions)]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = center
    pose.orientation.w = 1.0
    obj.primitive_poses = [pose]
    return obj


def pose_from_plan(pose_dict):
    """Convert the JSON pose representation into a geometry_msgs Pose."""
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = [
        float(v) for v in pose_dict['position_m']
    ]
    qx, qy, qz, qw = [float(v) for v in pose_dict['orientation_xyzw']]
    pose.orientation.x, pose.orientation.y = qx, qy
    pose.orientation.z, pose.orientation.w = qz, qw
    return pose


class GraspExecutor(Node):
    """Run one pick-and-place cycle per /grasp_executor/command 'start'."""

    def __init__(self):
        """Create clients, subscriptions and the command interface."""
        super().__init__('grasp_executor')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.config = {name: self.get_parameter(name).value for name in DEFAULTS}

        self.latest_plan = None
        self.latest_plan_stamp = None
        self.busy = False
        self.gripper_angle = None

        self.gripper_pub = self.create_publisher(
            Float64MultiArray, self.config['gripper_topic'], 10,
        )
        self.result_pub = self.create_publisher(String, '/grasp_result', 10)
        self.create_subscription(String, '/grasp_plan', self.on_plan, 10)
        self.create_subscription(
            String, '/grasp_executor/command', self.on_command, 10,
        )
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, 10)

        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.plan_client = self.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.cartesian_client = self.create_client(
            GetCartesianPath, '/compute_cartesian_path',
        )
        self.apply_client = self.create_client(
            ApplyPlanningScene, '/apply_planning_scene',
        )
        self.scene_client = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.execute_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')

    # ------------------------------------------------------------------ inputs

    def on_plan(self, message):
        """Cache the newest grasp plan."""
        try:
            plan = json.loads(message.data)
            plan['pregrasp']['position_m']
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
            self.get_logger().warning('Ignoring malformed plan: ' + str(error))
            return
        self.latest_plan = plan
        self.latest_plan_stamp = plan.get('stamp_s')

    def on_joint_state(self, message):
        """Track the measured gripper opening."""
        if 'gripper_controller' in message.name:
            index = message.name.index('gripper_controller')
            self.gripper_angle = float(message.position[index])

    def on_command(self, message):
        """Start one execution cycle in a worker thread."""
        command = message.data.strip().lower()
        if command != 'start':
            return
        if self.busy:
            self.publish_result({'accepted': False, 'reason': 'busy'})
            return
        self.busy = True
        threading.Thread(target=self.run_cycle, daemon=True).start()

    # ------------------------------------------------------------- small utils

    def publish_result(self, result):
        """Publish one JSON result message."""
        self.result_pub.publish(String(data=json.dumps(result, allow_nan=False)))

    def settle(self, seconds):
        """Sleep while executor threads keep servicing subscriptions."""
        time.sleep(max(0.0, seconds))

    def call(self, client, request, timeout_s, name):
        """Call a service and wait without spinning the node in this thread."""
        future = client.call_async(request)
        deadline = time.monotonic() + timeout_s
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            raise RuntimeError(name + ' timed out after ' + str(timeout_s) + ' s')
        return future.result()

    def wait_for_interfaces(self):
        """Fail early when MoveIt interfaces are unavailable."""
        for client, name, timeout in (
            (self.ik_client, 'compute_ik', 10.0),
            (self.plan_client, 'plan_kinematic_path', 10.0),
            (self.cartesian_client, 'compute_cartesian_path', 10.0),
            (self.apply_client, 'apply_planning_scene', 10.0),
            (self.scene_client, 'get_planning_scene', 10.0),
        ):
            if not client.wait_for_service(timeout_sec=timeout):
                raise RuntimeError('Service ' + name + ' unavailable')
        if not self.execute_client.wait_for_server(timeout_sec=10.0):
            raise RuntimeError('Action /execute_trajectory unavailable')

    def await_fresh_plan(self):
        """Wait for a plan newer than the one present when 'start' arrived."""
        previous = self.latest_plan_stamp
        deadline = time.monotonic() + float(self.config['plan_wait_timeout_s'])
        while time.monotonic() < deadline:
            stamp = self.latest_plan_stamp
            if self.latest_plan is not None and stamp != previous:
                return self.latest_plan
            time.sleep(0.05)
        raise RuntimeError('No fresh /grasp_plan received')

    def current_robot_state(self):
        """Query the MoveIt start state (single source of planning state)."""
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.ROBOT_STATE
        response = self.call(self.scene_client, request, 5.0, 'get_planning_scene')
        return response.scene.robot_state

    def set_gripper(self, angle):
        """Send one position command to the gripper controller."""
        self.gripper_pub.publish(Float64MultiArray(data=[float(angle)]))

    # -------------------------------------------------------------- scene setup

    def apply_collision_scene(self, plan):
        """Insert table and cube boxes, then allow base/table mounting contact."""
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.world.collision_objects = [
            box_collision_object(
                'table', self.config['base_frame'], self.config['table_size_m'],
                self.config['table_pose_m'],
            ),
            box_collision_object(
                self.config['grasp_object_id'], self.config['base_frame'],
                [float(self.config['object_size_m'])] * 3, plan['object_center_m'],
            ),
        ]
        if self.config['allow_base_table_contact']:
            query = GetPlanningScene.Request()
            query.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
            matrix = self.call(
                self.scene_client, query, 5.0, 'get_allowed_collision_matrix',
            ).scene.allowed_collision_matrix
            for label in ('g_base', 'table'):
                if label not in matrix.entry_names:
                    for row in matrix.entry_values:
                        row.enabled.append(False)
                    matrix.entry_names.append(label)
                    matrix.entry_values.append(
                        AllowedCollisionEntry(enabled=[False] * len(matrix.entry_names)),
                    )
            for a, b in ((matrix.entry_names.index('g_base'),
                          matrix.entry_names.index('table')),
                         (matrix.entry_names.index('table'),
                          matrix.entry_names.index('g_base'))):
                matrix.entry_values[a].enabled[b] = True
            request.scene.allowed_collision_matrix = matrix
        response = self.call(self.apply_client, request, 5.0, 'apply_planning_scene')
        if not response.success:
            raise RuntimeError('apply_planning_scene rejected')

    # ------------------------------------------------------------------ motion

    def plan_joint_goal(self, positions, name, planning_time_s=None,
                        planning_attempts=None):
        """Plan and execute to explicit arm joint positions."""
        request = GetMotionPlan.Request()
        plan = request.motion_plan_request
        plan.group_name = self.config['arm_group']
        plan.allowed_planning_time = float(
            self.config['planning_time_s'] if planning_time_s is None
            else planning_time_s,
        )
        plan.num_planning_attempts = int(
            self.config['planning_attempts'] if planning_attempts is None
            else planning_attempts,
        )
        plan.max_velocity_scaling_factor = float(self.config['velocity_scaling'])
        plan.max_acceleration_scaling_factor = float(self.config['acceleration_scaling'])
        plan.start_state = self.current_robot_state()
        constraints = Constraints()
        for joint, position in zip(self.config['arm_joint_names'], positions):
            constraints.joint_constraints.append(JointConstraint(
                joint_name=joint, position=float(position),
                tolerance_above=0.001, tolerance_below=0.001, weight=1.0,
            ))
        plan.goal_constraints = [constraints]
        response = self.call(
            self.plan_client, request, 20.0, name + '_plan',
        ).motion_plan_response
        if response.error_code.val != 1:
            raise RuntimeError(name + ' planning failed: ' + str(response.error_code.val))
        self.execute(response.trajectory, name)
        return response

    def go_home(self):
        """Return to the observation posture, retrying with a longer budget."""
        base_time = float(self.config['planning_time_s'])
        base_attempts = int(self.config['planning_attempts'])
        errors = []
        for factor in (1.0, 2.0):
            try:
                self.plan_joint_goal(
                    self.config['home_joint_positions'], 'home',
                    planning_time_s=base_time * factor,
                    planning_attempts=int(base_attempts * factor),
                )
                return
            except RuntimeError as error:
                errors.append(str(error))
        raise RuntimeError('; '.join(errors))

    def inverse_kinematics(self, pose, name):
        """Solve IK for one tool pose while avoiding collisions."""
        request = GetPositionIK.Request()
        ik = request.ik_request
        ik.group_name = self.config['arm_group']
        ik.ik_link_name = self.config['eef_link']
        ik.avoid_collisions = True
        ik.timeout.sec = 2
        ik.pose_stamped.header.frame_id = self.config['base_frame']
        ik.pose_stamped.pose = pose
        response = self.call(self.ik_client, request, 8.0, name + '_ik')
        if response.error_code.val != 1:
            raise RuntimeError(name + ' IK failed: ' + str(response.error_code.val))
        return response.solution

    def joint_goal_from_solution(self, solution):
        """Extract arm joint positions from an IK solution."""
        by_name = dict(zip(solution.joint_state.name, solution.joint_state.position))
        missing = [n for n in self.config['arm_joint_names'] if n not in by_name]
        if missing:
            raise RuntimeError('IK solution missing joints: ' + ','.join(missing))
        return [float(by_name[n]) for n in self.config['arm_joint_names']]

    def execute_pose(self, pose, name):
        """Joint-space motion to a tool pose (used for pregrasp poses)."""
        solution = self.inverse_kinematics(pose, name)
        self.plan_joint_goal(self.joint_goal_from_solution(solution), name)

    def execute_cartesian(self, pose, name):
        """Straight-line tool motion to a pose."""
        request = GetCartesianPath.Request()
        request.header.frame_id = self.config['base_frame']
        request.start_state = self.current_robot_state()
        request.group_name = self.config['arm_group']
        request.link_name = self.config['eef_link']
        request.max_step = float(self.config['cartesian_max_step_m'])
        request.revolute_jump_threshold = float(
            self.config['cartesian_jump_threshold_rad'],
        )
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = float(self.config['velocity_scaling'])
        request.max_acceleration_scaling_factor = float(
            self.config['acceleration_scaling'],
        )
        request.cartesian_speed_limited_link = self.config['eef_link']
        request.max_cartesian_speed = float(self.config['cartesian_speed_m_s'])
        request.waypoints = [pose]
        response = self.call(
            self.cartesian_client, request, 30.0, name + '_cartesian',
        )
        if response.error_code.val != 1 or response.fraction < 0.999:
            raise RuntimeError(
                name + ' Cartesian path incomplete: fraction='
                + str(round(response.fraction, 4))
                + ' code=' + str(response.error_code.val),
            )
        self.execute(response.solution, name)
        return response.fraction

    def execute(self, trajectory, name):
        """Send one trajectory to /execute_trajectory and wait for completion."""
        points = trajectory.joint_trajectory.points
        if not points:
            raise RuntimeError(name + ' produced an empty trajectory')
        last = points[-1].time_from_start
        duration = last.sec + last.nanosec * 1e-9
        goal = ExecuteTrajectory.Goal()
        goal.trajectory = trajectory
        sent = self.execute_client.send_goal_async(goal)
        deadline = time.monotonic() + 5.0
        while not sent.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not sent.done() or not sent.result().accepted:
            raise RuntimeError(name + ' execution rejected')
        completed = sent.result().get_result_async()
        deadline = time.monotonic() + max(60.0, duration * 6.0 + 20.0)
        while not completed.done() and time.monotonic() < deadline:
            time.sleep(0.1)
        if not completed.done():
            sent.result().cancel_goal_async()
            raise RuntimeError(name + ' execution timed out')
        status = completed.result().status
        code = completed.result().result.error_code.val
        if status != GoalStatus.STATUS_SUCCEEDED or code != 1:
            raise RuntimeError(
                name + ' execution failed: status=' + str(status) + ' code=' + str(code),
            )
        self.get_logger().info(
            name + ' executed in ' + str(round(duration, 2)) + ' sim s',
        )

    # ------------------------------------------------------------------ gripper

    def close_gripper(self):
        """Close in small steps until the configured target or finger stall."""
        steps = []
        command = float(self.config['gripper_open_rad'])
        target = float(self.config['gripper_close_rad'])
        step = float(self.config['gripper_close_step_rad'])
        tolerance = float(self.config['gripper_stall_tolerance_rad'])
        stalled = 0
        while command > target and stalled < 3:
            command = round(command - step, 3)
            self.set_gripper(command)
            self.settle(float(self.config['gripper_step_settle_s']))
            if self.gripper_angle is None:
                raise RuntimeError('No gripper joint state')
            steps.append({'command_rad': command,
                          'measured_rad': round(self.gripper_angle, 4)})
            stalled = stalled + 1 if command - self.gripper_angle > tolerance else 0
        return steps, stalled > 0

    def attach_object(self, plan):
        """Attach the cube to the tool for collision-aware transport."""
        attached = AttachedCollisionObject()
        attached.link_name = self.config['attach_link']
        attached.touch_links = list(self.config['attach_touch_links'])
        attached.object.id = self.config['grasp_object_id']
        attached.object.header.frame_id = self.config['attach_link']
        attached.object.operation = CollisionObject.ADD
        size = float(self.config['object_size_m'])
        attached.object.primitives = [
            SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[size, size, size]),
        ]
        pose = Pose()
        pose.position.z = float(self.config['attach_pose_z_m'])
        pose.orientation.x = 1.0
        attached.object.primitive_poses = [pose]
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.robot_state.attached_collision_objects = [attached]
        response = self.call(self.apply_client, request, 5.0, 'attach_object')
        if not response.success:
            raise RuntimeError('attach_object rejected')

    def detach_object(self):
        """Remove the attached cube from the planning scene."""
        attached = AttachedCollisionObject()
        attached.link_name = self.config['attach_link']
        attached.object.id = self.config['grasp_object_id']
        attached.object.operation = CollisionObject.REMOVE
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        request.scene.robot_state.attached_collision_objects = [attached]
        self.call(self.apply_client, request, 5.0, 'detach_object')

    def remove_world_object(self):
        """
        Drop the cube box from the world scene once it has been placed.

        The physical cube is not tracked after release; keeping its stale box
        at the old pick location caused false collisions on the way home.
        """
        obj = CollisionObject()
        obj.id = self.config['grasp_object_id']
        obj.operation = CollisionObject.REMOVE
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.world.collision_objects = [obj]
        self.call(self.apply_client, request, 5.0, 'remove_world_object')

    # ---------------------------------------------------------------- sequence

    def run_cycle(self):
        """Execute one pick-and-place cycle and publish the outcome."""
        started = time.monotonic()
        result = {'accepted': True, 'success': False, 'steps': []}
        try:
            plan = self.await_fresh_plan()
            result['plan_stamp_s'] = plan.get('stamp_s')
            result['object_center_m'] = plan['object_center_m']
            self.wait_for_interfaces()
            self.apply_collision_scene(plan)
            self.set_gripper(plan.get(
                'gripper_open_rad', self.config['gripper_open_rad'],
            ))
            self.settle(float(self.config['gripper_open_settle_s']))
            self.execute_pose(pose_from_plan(plan['pregrasp']), 'pregrasp')
            result['steps'].append('pregrasp')
            self.execute_cartesian(pose_from_plan(plan['grasp']), 'approach')
            result['steps'].append('approach')
            steps, stalled = self.close_gripper()
            result['close_steps'] = steps
            result['gripper_stall'] = stalled
            result['closed_measured_rad'] = steps[-1]['measured_rad']
            self.settle(0.5)
            self.attach_object(plan)
            result['steps'].append('close')
            self.execute_cartesian(pose_from_plan(plan['lift']), 'lift')
            result['steps'].append('lift')
            self.execute_pose(
                pose_from_plan(plan['place_pregrasp']), 'place_pregrasp',
            )
            result['steps'].append('place_pregrasp')
            self.execute_cartesian(
                pose_from_plan(plan['place_release']), 'place_descend',
            )
            result['steps'].append('place_descend')
            self.set_gripper(float(self.config['gripper_open_rad']))
            self.settle(float(self.config['gripper_open_settle_s']))
            self.execute_cartesian(
                pose_from_plan(plan['place_retreat']), 'place_retreat',
            )
            result['steps'].append('place_retreat')
            self.detach_object()
            try:
                self.remove_world_object()
            except Exception as error:  # noqa: BLE001 - stale box is not fatal
                self.get_logger().warning('remove_world_object failed: ' + str(error))
            try:
                self.go_home()
                result['steps'].append('home')
            except Exception as error:  # noqa: BLE001 - place already completed
                result['home_error'] = str(error)
                self.get_logger().error('Home return failed: ' + str(error))
            result['success'] = True
        except Exception as error:  # noqa: BLE001 - report every failure path
            result['error'] = str(error)
            self.get_logger().error('Grasp cycle failed: ' + str(error))
            try:
                self.detach_object()
            except Exception:  # noqa: BLE001 - recovery must not mask the error
                pass
            try:
                self.remove_world_object()
            except Exception:  # noqa: BLE001 - ignore missing world object
                pass
            try:
                self.set_gripper(float(self.config['gripper_open_rad']))
                self.go_home()
                result['recovered'] = True
            except Exception as recovery_error:  # noqa: BLE001
                result['recovery_error'] = str(recovery_error)
        result['duration_wall_s'] = round(time.monotonic() - started, 2)
        self.publish_result(result)
        self.busy = False


def main(args=None):
    """Run the executor with a multi-threaded executor for blocking calls."""
    from rclpy.executors import MultiThreadedExecutor

    rclpy.init(args=args)
    node = GraspExecutor()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

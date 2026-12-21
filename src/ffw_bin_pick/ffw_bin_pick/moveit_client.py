"""Thin blocking client for move_group (plan / execute / planning scene).

Call these from a worker thread while the node is spun by an executor in another thread
(the futures are completed by that executor; we only poll them here).
"""
import math
import time

from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    AttachedCollisionObject,
    CollisionObject,
    Constraints,
    JointConstraint,
    MotionPlanRequest,
    MoveItErrorCodes,
    OrientationConstraint,
    PlanningOptions,
    PlanningScene,
    PositionConstraint,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

ERROR_NAMES = {
    value: name for name, value in vars(MoveItErrorCodes).items()
    if name.isupper() and isinstance(value, int)
}


def error_name(code):
    return ERROR_NAMES.get(code, str(code))


class MoveItError(Exception):
    pass


class MoveItClient:
    def __init__(self, node, base_frame='base_link', timeout=20.0):
        self.node = node
        self.base_frame = base_frame
        self.timeout = timeout
        self.move_group = ActionClient(node, MoveGroup, '/move_action')
        self.execute = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
        self.apply_scene = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.ik = node.create_client(GetPositionIK, '/compute_ik')
        self.cartesian = node.create_client(GetCartesianPath, '/compute_cartesian_path')

    # --- waiting helpers ---
    def _wait(self, future, what, timeout=None, cancel_event=None):
        deadline = time.monotonic() + (timeout or self.timeout)
        while not future.done():
            if cancel_event is not None and cancel_event.is_set():
                raise MoveItError(f'{what}: cancelled')
            if time.monotonic() > deadline:
                raise MoveItError(f'{what}: timed out')
            time.sleep(0.01)
        return future.result()

    def wait_for_servers(self, timeout=5.0):
        missing = []
        if not self.move_group.wait_for_server(timeout_sec=timeout):
            missing.append('/move_action')
        if not self.apply_scene.wait_for_service(timeout_sec=timeout):
            missing.append('/apply_planning_scene')
        return missing

    # --- planning ---
    def plan_pose(self, group, link, pose, pipeline='ompl', planner='',
                  start_joints=None, velocity_scaling=0.2, acceleration_scaling=0.2,
                  position_tolerance=0.002, orientation_tolerance=0.01, planning_time=5.0,
                  attempts=5):
        goal = Constraints()
        pc = PositionConstraint()
        pc.header.frame_id = self.base_frame
        pc.link_name = link
        sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[position_tolerance])
        pc.constraint_region.primitives.append(sphere)
        region = Pose()
        region.position = pose.pose.position
        region.orientation.w = 1.0
        pc.constraint_region.primitive_poses.append(region)
        pc.weight = 1.0
        oc = OrientationConstraint()
        oc.header.frame_id = self.base_frame
        oc.link_name = link
        oc.orientation = pose.pose.orientation
        oc.absolute_x_axis_tolerance = orientation_tolerance
        oc.absolute_y_axis_tolerance = orientation_tolerance
        oc.absolute_z_axis_tolerance = orientation_tolerance
        oc.weight = 1.0
        goal.position_constraints.append(pc)
        goal.orientation_constraints.append(oc)
        return self._plan(group, goal, pipeline, planner, start_joints, velocity_scaling,
                          acceleration_scaling, planning_time, attempts)

    def plan_joints(self, group, names, positions, start_joints=None, velocity_scaling=0.2,
                    acceleration_scaling=0.2, planning_time=5.0, attempts=5, pipeline='ompl',
                    planner=''):
        goal = Constraints()
        for name, value in zip(names, positions):
            goal.joint_constraints.append(JointConstraint(
                joint_name=name, position=float(value), tolerance_above=0.005,
                tolerance_below=0.005, weight=1.0))
        return self._plan(group, goal, pipeline, planner, start_joints,
                          velocity_scaling, acceleration_scaling, planning_time, attempts)

    def plan_cartesian(self, group, link, pose, start_joints=None, velocity_scaling=0.1,
                       acceleration_scaling=0.1, max_step=0.005, revolute_jump=0.3):
        # Straight line of `link` to `pose`, IK solved every max_step metres from the previous
        # solution (more robust than one IK for the far end), collision-checked and
        # time-parameterized by move_group. Raises unless the whole line is achieved.
        req = GetCartesianPath.Request()
        req.header.frame_id = self.base_frame
        req.group_name = group
        req.link_name = link
        req.waypoints = [pose.pose]
        req.max_step = max_step
        req.jump_threshold = 0.0
        req.revolute_jump_threshold = revolute_jump
        req.prismatic_jump_threshold = 0.05
        req.avoid_collisions = True
        req.max_velocity_scaling_factor = velocity_scaling
        req.max_acceleration_scaling_factor = acceleration_scaling
        req.start_state.is_diff = True
        if start_joints is not None:
            names, positions = start_joints
            req.start_state.joint_state = JointState(name=list(names),
                                                     position=[float(p) for p in positions])
        resp = self._wait(self.cartesian.call_async(req), 'compute_cartesian_path')
        points = resp.solution.joint_trajectory.points
        if resp.fraction < 0.999 or len(points) < 2:
            raise MoveItError(f'cartesian path {group}: only {resp.fraction * 100:.0f}% '
                              f'({error_name(resp.error_code.val)})')
        end = points[-1].time_from_start
        if end.sec == 0 and end.nanosec == 0:
            raise MoveItError(f'cartesian path {group}: not time-parameterized')
        return resp.solution

    def compute_ik(self, group, link, pose, seed, timeout=0.05, avoid_collisions=True):
        # One IK solution for `link` at `pose`, searched from the seed (names, positions).
        # Returns (names, positions) of the group joints, or None.
        req = GetPositionIK.Request()
        req.ik_request.group_name = group
        req.ik_request.ik_link_name = link
        req.ik_request.pose_stamped = pose
        req.ik_request.avoid_collisions = avoid_collisions
        req.ik_request.timeout.nanosec = int(timeout * 1e9)
        req.ik_request.robot_state.is_diff = True
        names, positions = seed
        req.ik_request.robot_state.joint_state = JointState(
            name=list(names), position=[float(p) for p in positions])
        resp = self._wait(self.ik.call_async(req), 'compute_ik')
        if resp.error_code.val != MoveItErrorCodes.SUCCESS:
            return None
        solution = dict(zip(resp.solution.joint_state.name, resp.solution.joint_state.position))
        return list(names), [solution[n] for n in names]

    def _plan(self, group, goal, pipeline, planner, start_joints, velocity_scaling,
              acceleration_scaling, planning_time, attempts):
        # OMPL is randomized and its simplified path can fail the final collision validation;
        # retry a few times before giving up. Pilz is deterministic: one try.
        tries = 3 if pipeline == 'ompl' else 1
        for attempt in range(tries):
            try:
                return self._plan_once(group, goal, pipeline, planner, start_joints,
                                       velocity_scaling, acceleration_scaling, planning_time,
                                       attempts)
            except MoveItError:
                if attempt == tries - 1:
                    raise

    def _plan_once(self, group, goal, pipeline, planner, start_joints, velocity_scaling,
                   acceleration_scaling, planning_time, attempts):
        req = MotionPlanRequest()
        req.group_name = group
        req.pipeline_id = pipeline
        req.planner_id = planner
        req.num_planning_attempts = attempts
        req.allowed_planning_time = planning_time
        req.max_velocity_scaling_factor = velocity_scaling
        req.max_acceleration_scaling_factor = acceleration_scaling
        req.workspace_parameters.header.frame_id = self.base_frame
        req.workspace_parameters.min_corner.x = -2.0
        req.workspace_parameters.min_corner.y = -2.0
        req.workspace_parameters.min_corner.z = -0.5
        req.workspace_parameters.max_corner.x = 2.0
        req.workspace_parameters.max_corner.y = 2.0
        req.workspace_parameters.max_corner.z = 2.5
        req.start_state.is_diff = True
        if start_joints is not None:
            names, positions = start_joints
            req.start_state.joint_state = JointState(name=list(names),
                                                     position=[float(p) for p in positions])
        req.goal_constraints.append(goal)

        msg = MoveGroup.Goal()
        msg.request = req
        msg.planning_options = PlanningOptions()
        msg.planning_options.plan_only = True
        msg.planning_options.planning_scene_diff.is_diff = True
        msg.planning_options.planning_scene_diff.robot_state.is_diff = True

        what = f'plan {group} ({pipeline}/{planner or "default"})'
        goal_handle = self._wait(self.move_group.send_goal_async(msg), what)
        if not goal_handle.accepted:
            raise MoveItError(f'{what}: goal rejected')
        result = self._wait(goal_handle.get_result_async(), what,
                            timeout=planning_time * attempts + 10.0).result
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise MoveItError(f'{what}: {error_name(result.error_code.val)}')
        return result.planned_trajectory, result.trajectory_start

    # --- execution ---
    def execute_trajectory(self, trajectory, cancel_event=None):
        msg = ExecuteTrajectory.Goal()
        msg.trajectory = trajectory
        goal_handle = self._wait(self.execute.send_goal_async(msg), 'execute')
        if not goal_handle.accepted:
            raise MoveItError('execute: goal rejected')
        duration = trajectory.joint_trajectory.points[-1].time_from_start
        seconds = duration.sec + duration.nanosec * 1e-9
        future = goal_handle.get_result_async()
        try:
            result = self._wait(future, 'execute', timeout=seconds + 15.0,
                                cancel_event=cancel_event).result
        except MoveItError:
            goal_handle.cancel_goal_async()
            raise
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise MoveItError(f'execute: {error_name(result.error_code.val)}')

    # --- planning scene ---
    def _apply(self, scene):
        scene.is_diff = True
        scene.robot_state.is_diff = True
        req = ApplyPlanningScene.Request(scene=scene)
        resp = self._wait(self.apply_scene.call_async(req), 'apply_planning_scene')
        if not resp.success:
            raise MoveItError('apply_planning_scene failed')

    def box_object(self, object_id, center, size, quaternion_xyzw, frame=None,
                   operation=CollisionObject.ADD):
        obj = CollisionObject()
        obj.header.frame_id = frame or self.base_frame
        obj.id = object_id
        obj.operation = operation
        if operation == CollisionObject.ADD:
            obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX,
                                                 dimensions=[float(s) for s in size]))
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(v) for v in center)
            (pose.orientation.x, pose.orientation.y, pose.orientation.z,
             pose.orientation.w) = (float(v) for v in quaternion_xyzw)
            obj.primitive_poses.append(pose)
        return obj

    def set_world_boxes(self, add=(), remove_ids=()):
        # add: iterable of (id, center, size, quaternion_xyzw) in base_frame
        scene = PlanningScene()
        for object_id in remove_ids:
            scene.world.collision_objects.append(
                self.box_object(object_id, None, None, None, operation=CollisionObject.REMOVE))
        for object_id, center, size, q in add:
            scene.world.collision_objects.append(self.box_object(object_id, center, size, q))
        self._apply(scene)

    def attach_box(self, object_id, link, center_in_link, size, quaternion_in_link, touch_links):
        aco = AttachedCollisionObject()
        aco.link_name = link
        aco.object = self.box_object(object_id, center_in_link, size, quaternion_in_link,
                                     frame=link)
        aco.touch_links = list(touch_links)
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects.append(aco)
        self._apply(scene)

    def detach_all(self, link):
        # Remove every object attached to `link` (empty id = all).
        aco = AttachedCollisionObject()
        aco.link_name = link
        aco.object.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects.append(aco)
        self._apply(scene)

    def detach_and_remove(self, object_id, link):
        aco = AttachedCollisionObject()
        aco.link_name = link
        aco.object.id = object_id
        aco.object.operation = CollisionObject.REMOVE
        scene = PlanningScene()
        scene.robot_state.attached_collision_objects.append(aco)
        self._apply(scene)
        self.set_world_boxes(remove_ids=[object_id])


def last_joint_state(trajectory):
    # (names, positions) at the end of a RobotTrajectory, to chain the next plan's start state.
    jt = trajectory.joint_trajectory
    return list(jt.joint_names), list(jt.points[-1].positions)


def pose_stamped(frame, xyz, quaternion_xyzw, stamp=None):
    pose = PoseStamped()
    pose.header.frame_id = frame
    if stamp is not None:
        pose.header.stamp = stamp
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (float(v) for v in xyz)
    (pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z,
     pose.pose.orientation.w) = (float(v) for v in quaternion_xyzw)
    return pose


def yaw_quaternion(yaw):
    return [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)]

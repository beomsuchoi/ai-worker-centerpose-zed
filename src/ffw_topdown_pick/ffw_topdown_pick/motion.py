"""Plan the whole pick before sending any controller goal."""
import math

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
from ffw_bin_pick.moveit_client import (
    MoveItClient, MoveItError, error_name, last_joint_state, pose_stamped, yaw_quaternion)
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import AttachedCollisionObject, DisplayTrajectory, MoveItErrorCodes
import numpy as np
from rclpy.action import ActionClient
from rclpy.duration import Duration
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

from .cycle import placement
from .geometry import ArmFK, eef_pose, lift_candidates, require

PILZ = 'pilz_industrial_motion_planner'
CLOSE = .75


def quat(matrix):
    return Rotation.from_matrix(matrix).as_quat().tolist()


def path_points(traj, names):
    jt = traj.joint_trajectory
    require(len(jt.points) >= 2 and sorted(jt.joint_names) == sorted(names),
            'Unexpected MoveIt joint group or empty trajectory')
    q = np.array([p.positions for p in jt.points])[:, [jt.joint_names.index(n) for n in names]]
    times = [Duration.from_msg(p.time_from_start).nanoseconds for p in jt.points]
    require(np.isfinite(q).all() and times[0] >= 0 and np.all(np.diff(times) > 0),
            'Invalid trajectory points or times')
    return q


class Motion(MoveItClient):
    def __init__(self, node, cancel):
        super().__init__(node)
        self.cancel = cancel
        self.preview_pub = node.create_publisher(DisplayTrajectory, '/display_planned_path', 1)
        self.grippers = {s: ActionClient(node, FollowJointTrajectory,
                        f'/arm_{s}_controller/follow_joint_trajectory') for s in 'lr'}

    def check(self):
        if self.cancel.is_set() or not self.node.context.ok():
            raise InterruptedError('Cancel requested')

    def action(self, client, msg, label, timeout):
        self.check()
        pending = client.send_goal_async(msg)
        try:
            handle = self._wait(pending, label, timeout=4., cancel_event=self.cancel)
        except Exception:
            def stop_late(future):
                if not future.exception() and future.result().accepted:
                    future.result().cancel_goal_async()
            pending.add_done_callback(stop_late)
            raise
        if not handle.accepted:
            raise MoveItError(f'{label} rejected')
        try:
            result = self._wait(handle.get_result_async(), label, timeout, self.cancel)
        except Exception:
            handle.cancel_goal_async()
            raise
        self.check()
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            code = getattr(result.result.error_code, 'val', None)
            detail = error_name(code) if code is not None else result.result.error_string
            raise MoveItError(f'{label} failed ({detail})')
        return result.result

    def _plan(self, group, goal, pipeline, planner, start_joints, velocity_scaling,
              acceleration_scaling, planning_time, attempts):
        # Keep obstacles and payload local to this request, including during preview.
        msg = MoveGroup.Goal()
        req = msg.request
        req.group_name, req.pipeline_id, req.planner_id = group, pipeline, planner
        req.allowed_planning_time, req.num_planning_attempts = planning_time, attempts
        req.max_velocity_scaling_factor = velocity_scaling
        req.max_acceleration_scaling_factor = acceleration_scaling
        req.workspace_parameters.header.frame_id = 'base_link'
        low, high = req.workspace_parameters.min_corner, req.workspace_parameters.max_corner
        low.x, low.y, low.z = -2., -2., -.5
        high.x, high.y, high.z = 2., 2., 2.5
        # The generic 0.005 rad per-joint tolerance can move the TCP several
        # millimetres before a LIN segment. Tighten the approach goal here.
        for joint in goal.joint_constraints:
            joint.tolerance_above = joint.tolerance_below = .00015
        req.goal_constraints.append(goal)
        req.start_state.is_diff = True
        # The free arm, head, hand and lift are part of every collision check.
        positions = dict(self.initial)
        positions.update(zip(*start_joints))
        req.start_state.joint_state = JointState(name=list(positions),
                                                position=list(map(float, positions.values())))
        msg.planning_options.plan_only = True
        scene = msg.planning_options.planning_scene_diff
        scene.is_diff = scene.robot_state.is_diff = True
        # Pilz also reads the parent transform from the scene during LIN
        # sampling. Keep this private scene at the same virtual lift height
        # as the request, without changing the global planning scene.
        scene.robot_state.joint_state = req.start_state.joint_state
        scene.world.collision_objects = list(self.world)
        if self.payload is not None:
            scene.robot_state.attached_collision_objects.append(self.payload)
        result = self.action(self.move_group, msg, 'plan ' + (planner or pipeline), planning_time + 8.)
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise MoveItError(f'{planner}: {error_name(result.error_code.val)}')
        return result.planned_trajectory, result.trajectory_start

    def plan(self, description, current, tote, item, neighbours):
        require(self.move_group.wait_for_server(timeout_sec=8.), 'Missing /move_action')
        require(self.ik.wait_for_service(timeout_sec=8.), 'Missing /compute_ik')
        errors = []
        for height in lift_candidates(current['lift_joint'], self.node.max_drop):
            self.check()
            self.payload = None
            self.initial = {name: current[name] for name in self.node.ref}
            self.node.get_logger().info(f'Planning at lift_joint={height:.3f} m')
            try:
                return self.at_height(description, current, tote, item, neighbours, height)
            except (MoveItError, ValueError) as exc:
                self.check()
                errors.append(f'lift {height:.3f} m: {exc}')
        raise MoveItError('No complete path. ' + ' / '.join(errors))

    def at_height(self, description, current, tote, item, neighbours, height):
        side = item.side
        fk = ArmFK(description, side, height)
        seed = (fk.names, [current[n] for n in fk.names])
        link, group = f'end_effector_{side}_link', 'arm_' + side
        g = item.grasp
        x, y, z = map(float, g.position)
        pre = np.array([x, y, g.pregrasp_z])
        drop = None if self.node.coordinate_preview else placement(
            item, self.node.place_xy[side], self.node.lift_distance,
            self.node.settings.approach_clearance, self.node.place_z_offset)
        up = drop.up if drop is not None else np.array([x, y, g.lift_z])
        if self.node.coordinate_preview:
            require(not self.node.live,
                    'A physical pick needs a verified planning scene')
            self.world = []
            target = None
        else:
            # Keep the MoveIt world and all detected cuboids, even without a static bin.
            boxes = tote.collision_boxes() if tote is not None else ()
            self.world = [self.box_object('td_' + name, p, size, yaw_quaternion(yaw))
                          for name, p, size, yaw in boxes]
            self.world.extend(self.box_object(f'td_{i}', p, size, quat(r))
                              for i, (p, r, size) in enumerate(neighbours))
            target = self.box_object('td_target', item.center, item.size, quat(item.rot))

        # Plan the column with both arms parked. Include every obstacle and
        # the target. The end state becomes the fixed base for all arm requests.
        column, column_start = None, None
        if height != current['lift_joint']:
            if target is not None:
                self.world.append(target)
            try:
                column, column_start = self.plan_joints(
                    'lift', ['lift_joint'], [height], pipeline=PILZ, planner='PTP',
                    start_joints=(['lift_joint'], [current['lift_joint']]),
                    velocity_scaling=.08, acceleration_scaling=.08)
            finally:
                if target is not None:
                    self.world.pop()
            pos = path_points(column, ['lift_joint'])[:, 0]
            require(abs(pos[0] - current['lift_joint']) < .001 and abs(pos[-1] - height) < .001
                    and np.all(np.diff(pos) <= 1.e-7) and pos.min() >= -self.node.max_drop-1.e-6,
                    'Unexpected lift path')
            self.initial['lift_joint'] = height

        def pose(point, yaw):
            return pose_stamped('base_link', point, quat(eef_pose(yaw)))

        errors = []
        # Try the shorter side first. The other side is only a candidate
        # when its width is also below the gripper opening minus margin.
        yaws = [a + offset for a in g.yaw_candidates for offset in (math.pi, 0.)]
        if item.ik_hint is not None and item.ik_hint[1] == height:
            yaws.sort(key=lambda angle: angle != item.ik_hint[2])
        obstacles = list(self.world)
        for yaw in yaws:
            self.world = list(obstacles)
            self.check()
            self.payload = None
            try:
                hint = item.ik_hint
                if (hint is not None and hint[0] == description and
                        hint[1:4] == (height, yaw, g.pregrasp_z)):
                    pair = hint[4]
                else:
                    pair = fk.vertical_seed(pre, g.position, yaw, seed[1])
                self.check()
                grasp_joints = None
                if pair is None:
                    found = self.compute_ik(group, link, pose(pre, yaw),
                                            (list(self.initial), list(self.initial.values())),
                                            timeout=.1)
                    if found is None:
                        raise MoveItError('No IK at pregrasp')
                    values = dict(zip(*found))
                    joints = [values[n] for n in fk.names]
                else:
                    joints, grasp_joints = pair
                solution = fk.names, joints

                def linear(goal, goal_joints, start):
                    # Use the same lift-aware IK branch to define the end of
                    # the Cartesian LIN segment. Check the complete TCP trace.
                    opts = dict(pipeline=PILZ, planner='LIN', start_joints=start,
                                velocity_scaling=.08, acceleration_scaling=.08)
                    if goal_joints is not None:
                        return self.plan_joints(group, fk.names, goal_joints, **opts)[0]
                    return self.plan_pose(group, link, pose(goal, yaw), **opts)[0]
                if target is not None:
                    self.world.append(target)
                try:
                    try:
                        approach, start = self.plan_joints(
                            group, *solution, start_joints=seed, pipeline=PILZ, planner='PTP',
                            velocity_scaling=.15, acceleration_scaling=.15)
                    except MoveItError:
                        self.check()
                        # A joint-space straight line may sweep through the box.
                        # Route around it, preserving every obstacle in the scene.
                        approach, start = self.plan_joints(
                            group, *solution, start_joints=seed, pipeline='ompl',
                            velocity_scaling=.15, acceleration_scaling=.15, planning_time=2.)
                    fk.check_bounds(path_points(approach, fk.names))
                    down = linear(g.position, grasp_joints, last_joint_state(approach))
                    fk.check_line(path_points(down, fk.names), pre, g.position, yaw)
                finally:
                    if target is not None:
                        self.world.pop()

                if target is not None:
                    r = eef_pose(yaw)
                    size, center = item.size.copy(), item.center.copy()
                    if tote is not None:
                        bottom = center[2] - float(np.abs(item.rot[2]) @ size) / 2
                        require(abs(tote.floor_z - bottom) <= .020,
                                'Measured cuboid does not rest on the bin floor')
                        center[2] += max(0., tote.floor_z + .002 - bottom)
                    payload = AttachedCollisionObject(link_name=link)
                    payload.object = self.box_object('td_payload', r.T @ (center - g.position),
                                                     size, quat(r.T @ item.rot), frame=link)
                    payload.touch_links = [link] + [f'gripper_{side}_rh_p12_rn_{part}'
                                                    for part in ('base', 'r1', 'r2', 'l1', 'l2')]
                    self.payload = payload
                names, last = last_joint_state(down)
                closed = (names + [f'gripper_{side}_joint1'], last + [CLOSE])
                up_joints = joints if np.allclose(pre, up) else None
                lift = linear(up, up_joints, closed)
                fk.check_line(path_points(lift, fk.names), g.position, up, yaw)
                paths = {}
                if column is not None:
                    paths['Lower column'] = column
                    start = column_start
                paths.update(Approach=approach, Descend=down, Lift=lift)
                if drop is not None:
                    paths.update(self.place_and_return(
                        item, fk, yaw, linear, drop, lift, column is not None, height))
                self.preview_pub.publish(DisplayTrajectory(
                    trajectory_start=start, trajectory=list(paths.values())))
                self.node.get_logger().info(
                    f'{side} TCP x={x:.3f} y={y:.3f} z={pre[2]:.3f}->{z:.3f}->{up[2]:.3f}, '
                    f'yaw={math.degrees(yaw):.1f} deg, lift_joint={height:.3f} m')
                if drop is not None:
                    self.node.get_logger().info(
                        f'Place TCP {drop.release.round(4)} m. Planned ' + ' -> '.join(paths))
                return paths, height
            except (MoveItError, ValueError) as exc:
                self.check()
                errors.append(f'yaw {math.degrees(yaw):.1f}: {exc}')
        raise MoveItError('No valid complete path. ' + ' / '.join(errors))

    def place_and_return(self, item, fk, yaw, linear, drop, lift, restore_column, height):
        """Chain exact stage endpoints. Do not send a goal until every plan succeeds."""
        side = item.side
        gripper = f'gripper_{side}_joint1'

        def after(path, grip):
            names, q = last_joint_state(path)
            return names + [gripper], q + [grip]

        # Pilz LIN preserves the tool orientation throughout the loaded traverse.
        carry = linear(drop.hover, None, after(lift, CLOSE))
        fk.check_transfer(path_points(carry, fk.names), drop.up, drop.hover, yaw)
        lower = linear(drop.release, None, after(carry, CLOSE))
        fk.check_line(path_points(lower, fk.names), drop.hover, drop.release, yaw)

        # Release here in the hypothetical scene. Keep the placed object in
        # the world for retreat, arm return and any final column motion.
        self.payload = None
        self.world.append(self.box_object('td_placed', drop.center, item.size, quat(item.rot)))
        hover_joints = path_points(carry, fk.names)[-1].tolist()
        retreat = linear(drop.hover, hover_joints, after(lower, 0.))
        fk.check_line(path_points(retreat, fk.names), drop.release, drop.hover, yaw)
        arm_init = [self.node.ref[n] for n in fk.names]
        kwargs = dict(start_joints=after(retreat, 0.), velocity_scaling=.15,
                      acceleration_scaling=.15)
        try:
            park, _ = self.plan_joints('arm_' + side, fk.names, arm_init,
                                       pipeline=PILZ, planner='PTP', **kwargs)
        except MoveItError:
            self.check()
            park, _ = self.plan_joints('arm_' + side, fk.names, arm_init,
                                       pipeline='ompl', planning_time=2., **kwargs)
        joints = path_points(park, fk.names)
        fk.check_bounds(joints)
        require(np.max(abs(joints[-1] - arm_init)) < .002, 'Arm missed init goal')
        stages = {'Transfer': carry, 'Place': lower, 'Retreat': retreat, 'Return arm': park}
        if restore_column:
            names, q = after(park, 0.)
            restore, _ = self.plan_joints(
                'lift', ['lift_joint'], [self.node.ref['lift_joint']],
                start_joints=(names + ['lift_joint'], q + [height]),
                pipeline=PILZ, planner='PTP', velocity_scaling=.08, acceleration_scaling=.08)
            pos = path_points(restore, ['lift_joint'])[:, 0]
            require(abs(pos[0]-height) < .001 and abs(pos[-1]-self.node.ref['lift_joint']) < .001
                    and np.all(np.diff(pos) >= -1.e-7), 'Invalid column return')
            stages['Restore column'] = restore
        return stages

    def run_arm(self, trajectory):
        msg = ExecuteTrajectory.Goal(trajectory=trajectory)
        t = Duration.from_msg(trajectory.joint_trajectory.points[-1].time_from_start)
        result = self.action(self.execute, msg, 'execute', t.nanoseconds * 1e-9 + 10.)
        require(result.error_code.val == MoveItErrorCodes.SUCCESS,
                'Arm action ' + error_name(result.error_code.val))

    def grip(self, side, closed):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [f'gripper_{side}_joint1']
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[CLOSE if closed else 0.], time_from_start=Duration(seconds=2.).to_msg())]
        label = 'close gripper' if closed else 'open gripper'
        result = self.action(self.grippers[side], goal, label, 6.)
        require(result.error_code == 0, 'Gripper error ' + result.error_string)

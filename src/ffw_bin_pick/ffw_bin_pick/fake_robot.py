#!/usr/bin/env python3
"""Offline stand-in for the AI Worker follower (rehearsal only, never on the robot network).

Provides what the bin picking stack talks to:
  /joint_states                                   (positions + velocities, 50 Hz)
  /arm_<l|r>_controller/follow_joint_trajectory   (MoveIt execution)
  /leader/joint_trajectory_command_broadcaster_<left|right>/joint_trajectory  (arms + gripper)
  /leader/joystick_controller_left/joint_trajectory   (head)
  /leader/joystick_controller_right/joint_trajectory  (lift)
Trajectories are followed by linear interpolation in time; there is no dynamics.
"""
import os
import threading
import time

from control_msgs.action import FollowJointTrajectory
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory

# Start like the real robot right after bringup: every joint at 0 (arms straight down, lift at
# the top, head level).
START = {
    **{f'arm_l_joint{i + 1}': 0.0 for i in range(7)},
    **{f'arm_r_joint{i + 1}': 0.0 for i in range(7)},
    'gripper_l_joint1': 0.0, 'gripper_r_joint1': 0.0,
    'lift_joint': 0.0, 'head_joint1': 0.0, 'head_joint2': 0.0,
    **{f'{w}_wheel_{k}': 0.0 for w in ('left', 'right', 'rear') for k in ('steer', 'drive')},
}
# gripper_<side>_joint2..4 are URDF mimic joints: robot_state_publisher fills them in.


def duration(d):
    return d.sec + d.nanosec * 1e-9


class Follower:
    """Linear interpolation of one JointTrajectory from the state at its arrival."""

    def __init__(self, traj, start_positions):
        self.names = list(traj.joint_names)
        self.times = [0.0] + [duration(p.time_from_start) for p in traj.points]
        self.points = [start_positions] + [list(p.positions) for p in traj.points]
        self.t0 = time.monotonic()

    @property
    def end_time(self):
        return self.t0 + self.times[-1]

    def sample(self, now):
        t = now - self.t0
        if t >= self.times[-1]:
            return dict(zip(self.names, self.points[-1])), True
        k = max(i for i, ti in enumerate(self.times) if ti <= t)
        t1, t2 = self.times[k], self.times[k + 1]
        a = 0.0 if t2 <= t1 else (t - t1) / (t2 - t1)
        p1, p2 = self.points[k], self.points[k + 1]
        return {n: p1[i] + a * (p2[i] - p1[i]) for i, n in enumerate(self.names)}, False


class FakeRobot(Node):
    def __init__(self):
        super().__init__('fake_ai_worker')
        self.lock = threading.Lock()
        self.positions = dict(START)
        self.velocities = {n: 0.0 for n in self.positions}
        self.followers = {}          # key -> Follower
        group = ReentrantCallbackGroup()
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_timer(0.02, self.tick, callback_group=group)
        for key, topic in (
            ('arm_l_topic', '/leader/joint_trajectory_command_broadcaster_left/joint_trajectory'),
            ('arm_r_topic', '/leader/joint_trajectory_command_broadcaster_right/joint_trajectory'),
            ('head_topic', '/leader/joystick_controller_left/joint_trajectory'),
            ('lift_topic', '/leader/joystick_controller_right/joint_trajectory'),
        ):
            self.create_subscription(JointTrajectory, topic,
                                     lambda msg, k=key: self.on_topic(k, msg), 10,
                                     callback_group=group)
        for side in ('arm_l', 'arm_r', 'lift', 'head'):
            ActionServer(self, FollowJointTrajectory,
                         f'/{side}_controller/follow_joint_trajectory',
                         execute_callback=lambda gh, s=side: self.on_action(s, gh),
                         goal_callback=lambda _goal: GoalResponse.ACCEPT,
                         cancel_callback=lambda _gh: CancelResponse.ACCEPT,
                         callback_group=group)
        self.get_logger().info('fake AI Worker ready (offline rehearsal)')

    def _start(self, key, traj):
        with self.lock:
            # A new command on any joint replaces older commands on those joints.
            for other in list(self.followers):
                if set(self.followers[other].names) & set(traj.joint_names):
                    del self.followers[other]
            start = [self.positions.get(n, 0.0) for n in traj.joint_names]
            follower = Follower(traj, start)
            self.followers[key] = follower
        return follower

    def on_topic(self, key, msg):
        if msg.points:
            self._start(key, msg)

    def on_action(self, side, goal_handle):
        traj = goal_handle.request.trajectory
        follower = self._start(f'action_{side}', traj)
        result = FollowJointTrajectory.Result()
        while time.monotonic() < follower.end_time + 0.05:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return result
            with self.lock:
                if self.followers.get(f'action_{side}') is not follower:
                    goal_handle.abort()
                    result.error_code = FollowJointTrajectory.Result.INVALID_GOAL
                    return result
            time.sleep(0.02)
        goal_handle.succeed()
        result.error_code = FollowJointTrajectory.Result.SUCCESSFUL
        return result

    def tick(self):
        now = time.monotonic()
        with self.lock:
            previous = dict(self.positions)
            for key in list(self.followers):
                values, done = self.followers[key].sample(now)
                self.positions.update(values)
                if done and not key.startswith('action_'):
                    del self.followers[key]
            self.velocities = {n: (self.positions[n] - previous.get(n, self.positions[n])) / 0.02
                               for n in self.positions}
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(self.positions)
            msg.position = [float(v) for v in self.positions.values()]
            msg.velocity = [float(self.velocities[n]) for n in msg.name]
        self.pub.publish(msg)


def main(args=None):
    if (os.environ.get('RMW_IMPLEMENTATION') == 'rmw_zenoh_cpp'
            or os.environ.get('ROS_DOMAIN_ID', '0') == '67'):
        raise SystemExit('fake_robot refuses to run on the robot network (zenoh / domain 67). '
                         'Open a fresh terminal without zenoh_env.sh and set another '
                         'ROS_DOMAIN_ID (e.g. export ROS_DOMAIN_ID=99).')
    rclpy.init(args=args)
    node = FakeRobot()
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Move to the bin picking start pose, group by group, and confirm arrival.

Reads config/bin_pick_initial_positions.yaml (same layout as ffw_centerpose's
joint_trajectory_topic_executor) and runs the groups in this order:
  left arm -> right arm -> lift + head (together)
Unlike the one-shot executor it waits until the command topic is connected before sending
(a message published before discovery is lost), and it waits for the joints to actually arrive.
"""
import os
import sys
import time

from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from ffw_bin_pick.robot_check import RobotStateCheck
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
import yaml

ORDER = [['arm_l_joint_trajectory_executor'], ['arm_r_joint_trajectory_executor'],
         ['lift_joint_trajectory_executor', 'head_joint_trajectory_executor']]


class InitialPose(Node):
    def __init__(self, groups):
        super().__init__('bin_pick_initial_pose')
        self.groups = groups
        self.positions = {}
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.pubs = {name: self.create_publisher(JointTrajectory, g['trajectory_topic'], 10)
                     for name, g in groups.items()}
        self.state_check = RobotStateCheck(self)

    def on_joints(self, msg):
        self.positions.update(zip(msg.name, msg.position))

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def current(self, joints):
        return [self.positions.get(j) for j in joints]

    def trajectory(self, joints, start, goal, duration, points=100):
        traj = JointTrajectory()
        traj.joint_names = list(joints)
        for i in range(1, points + 1):
            s = i / points
            blend = 10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5      # quintic, zero end velocity
            t = duration * s
            traj.points.append(JointTrajectoryPoint(
                positions=[a + blend * (b - a) for a, b in zip(start, goal)],
                time_from_start=Duration(sec=int(t), nanosec=int((t % 1.0) * 1e9))))
        return traj

    def run_stage(self, names):
        moves = []
        for name in names:
            g = self.groups[name]
            joints = list(g['joint_names'])
            goal = [float(v) for v in g[g['step_names'][0]]]
            pub = self.pubs[name]
            deadline = time.monotonic() + 10.0
            while pub.get_subscription_count() == 0 or None in self.current(joints):
                if time.monotonic() > deadline:
                    self.get_logger().error(
                        f'{name}: no subscriber on {g["trajectory_topic"]} or no joint states')
                    return False
                self.spin_for(0.1)
            start = self.current(joints)
            duration = float(g.get('duration', 8.0))
            pub.publish(self.trajectory(joints, start, goal, duration))
            self.get_logger().info(f'{name}: moving ({duration:.0f} s)')
            now = time.monotonic()
            moves.append((name, joints, goal, float(g.get('position_tolerance', 0.02)),
                          now + duration, now + duration + 10.0))
        for name, joints, goal, tol, done_time, deadline in moves:
            while True:
                err = max(abs(c - t) for c, t in zip(self.current(joints), goal))
                # Wait for the whole motion time, then for the joints to settle.
                if time.monotonic() >= done_time and err < tol:
                    self.get_logger().info(f'{name}: reached (max error {err:.4f})')
                    break
                if time.monotonic() > deadline:
                    self.get_logger().error(
                        f'{name}: not within {tol} of the target after the motion time '
                        f'(max error {err:.4f}); check the robot before continuing')
                    return False
                self.spin_for(0.1)
        return True


def main(args=None):
    path = os.path.join(get_package_share_directory('ffw_bin_pick'), 'config',
                        'bin_pick_initial_positions.yaml')
    with open(path) as f:
        groups = {name: v['ros__parameters'] for name, v in yaml.safe_load(f).items()}
    rclpy.init(args=args)
    node = InitialPose(groups)
    ok = True
    try:
        # Like the centerpose executor: start as soon as joint states are in (discovery over
        # Zenoh can take a few seconds).
        deadline = time.monotonic() + 10.0
        while time.monotonic() < deadline and node.state_check.problems(node.positions)[0]:
            node.spin_for(0.2)
        blocking, warnings = node.state_check.problems(node.positions)
        for w in warnings:
            node.get_logger().warn(w)
        if blocking:
            for b in blocking:
                node.get_logger().error(f'NOT MOVING: {b}')
            ok = False
            raise KeyboardInterrupt
        for stage in ORDER:
            if not node.run_stage([n for n in stage if n in groups]):
                ok = False
                break
        if ok:
            node.get_logger().info('initial pose reached')
    except KeyboardInterrupt:
        ok = False
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()

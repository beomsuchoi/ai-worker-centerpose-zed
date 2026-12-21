"""Offline SG2 integration test. All state and command topics use private test names."""
import os
from pathlib import Path
import subprocess
import tempfile
import time
from uuid import uuid4

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import rclpy
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory
import yaml

PKG = 'ffw_topdown_init'
BINARY = Path(get_package_prefix(PKG)) / 'lib' / PKG / 'find_init'
CONFIG = Path(get_package_share_directory(PKG)) / 'config' / 'scene.yaml'
TOPICS = ('joystick_controller_right', 'joint_trajectory_command_broadcaster_left',
          'joint_trajectory_command_broadcaster_right', 'joystick_controller_left')


def run():
    if (os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or os.environ.get('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'
            or os.environ.get('ROS_DOMAIN_ID') != '183' or os.environ.get('ROS_STATIC_PEERS')):
        raise RuntimeError('Run in isolated domain 183 on localhost')
    rclpy.init()
    prefix = '/test_init_' + uuid4().hex
    node = rclpy.create_node('test_return', namespace=prefix)
    state = node.create_publisher(JointState, prefix + '/state', 1)
    args = [str(BINARY), '--ros-args', '-r', '/joint_states:=' + prefix + '/state']
    goal = dict(lift_joint=0., head_joint1=.6951, head_joint2=0.,
                gripper_l_joint1=0., gripper_r_joint1=0.)
    left = yaml.safe_load(CONFIG.read_text())['find_init']['ros__parameters']['park_left']
    for i, value in enumerate(left, 1):
        goal[f'arm_l_joint{i}'] = value
        goal[f'arm_r_joint{i}'] = -value if i in (2, 3, 5, 7) else value
    q = {}
    sent = []

    def receive(msg):
        names = msg.joint_names
        first, last = msg.points[0], msg.points[-1]
        assert all(abs(q[k] - v) < 1e-6 for k, v in zip(names, first.positions))
        assert all(abs(goal[k] - v) < 1e-6 for k, v in zip(names, last.positions))
        times = [pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in msg.points]
        assert all(a < b for a, b in zip(times, times[1:]))
        sent.append(names[0])
        q.update(zip(names, last.positions))

    for i, controller in enumerate(TOPICS):
        dest = prefix + '/command_' + str(i)
        args.extend(['-r', '/leader/' + controller + '/joint_trajectory:=' + dest])
        node.create_subscription(JointTrajectory, dest, receive, 5)

    def check(label, start, expected, execute=False, success=True):
        q.clear()
        q.update(start)
        sent.clear()
        option = 'execute_motion' if execute else 'preview_from_current'
        with tempfile.TemporaryFile() as out:
            proc = subprocess.Popen(args + ['-p', option + ':=true'], stdout=out, stderr=out)
            try:
                deadline = time.monotonic() + 25.
                while proc.poll() is None:
                    assert time.monotonic() < deadline, label
                    msg = JointState(name=list(q), position=list(q.values()))
                    msg.header.stamp = node.get_clock().now().to_msg()
                    state.publish(msg)
                    rclpy.spin_once(node, timeout_sec=.02)
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(4.)
            out.seek(0)
            log = out.read().decode(errors='replace')
        print(label, proc.returncode, sent, log.splitlines()[-1], flush=True)
        assert (proc.returncode == 0) == success and expected in log, log[-1400:]
        return list(sent)

    try:
        assert not check('home', dict.fromkeys(goal, 0.), 'Preview complete')
        above = dict(goal, lift_joint=-.05, head_joint2=.08)
        above.update({f'arm_l_joint{i}': v for i, v in enumerate(
            [-.9048649, .6256238, -1.3750506, -1.6104289, -.6642899, -.577849, -1.3518854], 1)})
        assert not check('above basket', above, 'Preview complete')
        assert not check('already parked', goal, 'Already at symmetric init', execute=True)
        assert not check('bad start', dict(goal, lift_joint=-.65),
                         'outside URDF joint limits', execute=True, success=False)
        shifted = dict(goal, lift_joint=-.03, head_joint2=.1, arm_l_joint1=-1.46, arm_r_joint3=1.55)
        assert check('mock controllers', shifted, 'Symmetric init reached', execute=True) == [
            'lift_joint', 'arm_l_joint1', 'arm_r_joint1', 'head_joint1']
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    run()

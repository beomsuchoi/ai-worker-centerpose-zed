#!/usr/bin/env python3
"""Offline demo: wait for the initial pose, then pick the virtual object(s) once per arm.

Started by bin_pick_demo.launch.py (fake robot only). Watch it in RViz.
"""
import os
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger


class DemoRunner(Node):
    def __init__(self):
        super().__init__('bin_pick_demo_runner')
        self.declare_parameter('lift_target', -0.20)
        self.declare_parameter('runs', 1)
        self.lift_target = float(self.get_parameter('lift_target').value)
        self.runs = int(self.get_parameter('runs').value)
        self.joints = {}
        self.status = ''
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.create_subscription(String, '/bin_pick/status', self.on_status, 10)
        self.client = self.create_client(Trigger, '/bin_pick/test_virtual')

    def on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))

    def on_status(self, msg):
        self.status = msg.data

    def spin_until(self, condition, timeout, what):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not condition():
            if time.monotonic() > deadline:
                raise TimeoutError(what)
            rclpy.spin_once(self, timeout_sec=0.1)

    def run(self):
        self.get_logger().info(f'waiting for the initial pose (lift {self.lift_target:.2f})')
        self.spin_until(lambda: abs(self.joints.get('lift_joint', 0.0) - self.lift_target) < 0.015,
                        180.0, 'initial pose')
        self.spin_until(lambda: self.client.service_is_ready(), 60.0, '/bin_pick/test_virtual')
        self.spin_until(lambda: self.status == 'idle', 60.0, 'bin_pick idle')
        time.sleep(3.0)   # let the head / right arm finish settling on screen
        for run in range(self.runs):
            self.get_logger().info(f'demo pick {run + 1}/{self.runs}: /bin_pick/test_virtual')
            future = self.client.call_async(Trigger.Request())
            self.spin_until(future.done, 30.0, 'test_virtual response')
            self.get_logger().info(future.result().message)
            if not future.result().success:
                return
            self.spin_until(lambda: self.status not in ('idle', ''), 30.0, 'start')
            self.spin_until(lambda: self.status == 'idle', 600.0, 'finish')
            time.sleep(2.0)
        self.get_logger().info('demo finished; call /bin_pick/test_virtual again to repeat')


def main(args=None):
    if (os.environ.get('RMW_IMPLEMENTATION') == 'rmw_zenoh_cpp'
            or os.environ.get('ROS_DOMAIN_ID', '0') == '67'):
        raise SystemExit('demo_runner is for the offline demo only (not zenoh / domain 67)')
    rclpy.init(args=args)
    node = DemoRunner()
    try:
        node.run()
    except (TimeoutError, KeyboardInterrupt) as exc:
        node.get_logger().error(f'demo stopped: {exc}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

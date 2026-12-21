"""Isolated integration check using TaskUiNode, a synthetic camera and real MoveIt.

Run only with an unused local domain as shown in README. Use --fake-cycle to exercise the local fake controllers.
"""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory as share
from ffw_task_ui.parser import parse_capture
from ffw_task_ui.ros_adapter import TaskUiNode
from geometry_msgs.msg import TransformStamped
import rclpy
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster
from vision_msgs.msg import Detection3D, Detection3DArray
from ffw_topdown_pick.geometry import read_scene


def main():
    if (os.getenv('ROS_DOMAIN_ID') != '183' or os.getenv('RMW_IMPLEMENTATION') != 'rmw_fastrtps_cpp'
            or os.getenv('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'
            or os.getenv('ROS_STATIC_PEERS')):
        raise RuntimeError('Use the isolated environment in README')
    rclpy.init()
    ui = TaskUiNode()
    fake = '--fake-cycle' in sys.argv
    proc = publisher = robot = None
    try:
        ref, _, _, _ = read_scene(Path(share('ffw_topdown_init'))/'config/scene.yaml')
        model = Path(share('ffw_bin_pick'))/'config/robot_description_sg2_real.urdf'
        topic = '/topdown_test/detections'
        for _ in range(10):
            rclpy.spin_once(ui, timeout_sec=.1)
        if ui.count_publishers('/joint_states') or ui.discover_targets():
            raise RuntimeError('Test domain in use')
        publisher = subprocess.Popen(
            ['ros2', 'run', 'robot_state_publisher', 'robot_state_publisher', str(model)],
            start_new_session=True)
        if fake:
            # Never use a live robot or a pre-existing MoveIt server in this test.
            if any('controller' in name or 'move_group' in name for name in ui.get_node_names()):
                raise RuntimeError('Another controller or planner in test domain')
            script = ('from ffw_bin_pick import fake_robot as f; '
                      f'f.START.update({dict((k, float(v)) for k, v in ref.items())!r}); f.main()')
            robot = subprocess.Popen([sys.executable, '-c', script], start_new_session=True)
        else:
            js = ui.create_publisher(JointState, '/joint_states', 2)
        camera = ui.create_publisher(Detection3DArray, topic, 2)
        statuses = []
        ui.create_subscription(String, '/topdown_pick/status', lambda m: statuses.append(m.data), 10)
        state = JointState(name=list(ref), position=list(ref.values()), velocity=[0.] * len(ref))
        tf = TransformStamped()
        tf.header.frame_id = 'base_link'
        tf.child_frame_id = 'test_camera'
        tf.transform.translation.x = .1
        tf.transform.translation.z = 1.5
        tf.transform.rotation.x = 1.
        tf.transform.rotation.w = 0.
        static_tf = StaticTransformBroadcaster(ui)
        static_tf.sendTransform(tf)
        det = Detection3D()
        det.bbox.center.orientation.x = 1.
        det.bbox.center.orientation.w = 0.
        p = det.bbox.center.position
        p.x, p.y, p.z = .26, -.025, .663
        size = det.bbox.size
        size.x, size.y, size.z = .08, .05, .11
        if fake:
            # Approximate the logged successful grasp using a 22 cm test object.
            size.x, size.y, size.z = .05, .08, .22
            p.z = 1.5 - .9182
        msg = Detection3DArray(detections=[det])
        msg.header.frame_id = tf.child_frame_id

        def update():
            state.header.stamp = msg.header.stamp = ui.get_clock().now().to_msg()
            if not fake:
                js.publish(state)
            camera.publish(msg)

        ui.create_timer(.02, update)

        def wait(condition, timeout=12.):
            start = time.monotonic()
            while not condition():
                assert proc.poll() is None, 'Launch exited'
                assert time.monotonic() - start < timeout, ('Timeout', statuses)
                rclpy.spin_once(ui, timeout_sec=.02)

        proc = subprocess.Popen(['ros2', 'launch', 'ffw_topdown_pick', 'topdown_pick.launch.py',
                                 'start_ui:=false', 'start_rviz:=false',
                                 'execute_motion:=' + ('true' if fake else 'false'),
                                 'detections_topic:=' + topic], start_new_session=True)
        wait(lambda: '/topdown_pick' in ui.discover_targets(), 20.)
        clients = ui.set_target('/topdown_pick')
        wait(lambda: all(c.service_is_ready() for c in clients.values()))

        def call(name, success=True):
            f = clients[name].call_async()
            wait(f.done)
            r = f.result()
            print(name, r.success, r.message, flush=True)
            assert r.success == success
            return r.message

        start = time.monotonic()
        wait(lambda: '/compute_ik' in dict(ui.get_service_names_and_types()), 25.)
        wait(lambda: time.monotonic() - start > 4)
        call('execute', False)
        call('capture')
        call('cancel')
        call('execute', False)
        for side in ('left', 'right'):
            # Account for the 10 cm camera transform and the 6 cm pick correction.
            p.x = .3643 if fake else (float(sys.argv[1]) - .16 if len(sys.argv) > 1 else .20)
            p.y = (.0835 if fake else .025) * (-1 if side == 'left' else 1)
            start = time.monotonic()
            wait(lambda: time.monotonic() - start > .3)
            text = call('capture')
            point, = parse_capture(text)
            assert side in text and abs(point[0] - p.x - .10 - .06) < 1e-4
            assert abs(point[1] + p.y) < 1e-4 and abs(point[2] - (.9682 if fake else .832)) < 1e-4
            statuses.clear()
            call('execute')
            done = 'CYCLE COMPLETE' if fake else 'PREVIEW COMPLETE'
            wait(lambda: any(s.startswith((done, 'Stopped')) for s in statuses), 75.)
            print(side, statuses, flush=True)
            assert statuses[-1].startswith(done)
            if fake:
                assert [s for s in statuses[1:-1] if 'column' not in s] == [
                    'Approach', 'Descend', 'Close gripper', 'Lift', 'Transfer', 'Place',
                    'Open gripper', 'Retreat', 'Return arm']
            call('execute', False)
        print('BOTH MOCK CYCLES PASSED' if fake else 'BOTH PREVIEWS PASSED', flush=True)
    finally:
        if proc and proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=5)
        if robot and robot.poll() is None:
            os.killpg(robot.pid, signal.SIGINT)
            robot.wait(timeout=6)
        if publisher and publisher.poll() is None:
            os.killpg(publisher.pid, signal.SIGINT)
            publisher.wait(timeout=6)
        ui.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

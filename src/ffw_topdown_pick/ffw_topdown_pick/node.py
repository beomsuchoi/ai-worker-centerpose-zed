"""One operator-triggered pick, with optional place and return to the configured init."""
from collections import deque
from pathlib import Path
import threading
import time

from ament_index_python.packages import get_package_share_directory as share
from geometry_msgs.msg import TransformStamped
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener, StaticTransformBroadcaster
from vision_msgs.msg import Detection3DArray

from .cycle import destination
from .geometry import (ArmFK, EEF_TOOL, check_init, read_scene, require, rotation,
                       capture_ik, coordinate_heights, prepare_execution, select_item, transform_objects, xyz)
from .motion import Motion, quat


class PickServer(Node):
    def __init__(self):
        super().__init__('topdown_pick')
        self.arm = self.declare_parameter('arm_mode', 'auto').value
        require(self.arm in ('left', 'right', 'auto'), 'Choose left, right or auto')
        scene = self.declare_parameter('scene_file', str(
            Path(share('ffw_topdown_init')) / 'config/scene.yaml')).value
        self.ref, self.tote, self.settings, measured = read_scene(scene)
        self.live = self.declare_parameter('execute_motion', False).value
        self.pick_x_offset = self.declare_parameter('pick_x_offset', .06).value
        require(np.isfinite(self.pick_x_offset), 'Invalid pick_x_offset')
        self.place_xy = {
            'l': destination(self.declare_parameter('place_left_xy', '[0.40,0.38]').value),
            'r': destination(self.declare_parameter('place_right_xy', '[0.40,-0.38]').value)}
        self.place_z_offset = self.declare_parameter('place_z_offset', 0.).value
        require(np.isfinite(self.place_z_offset), 'Invalid place_z_offset')
        self.lift_distance = self.declare_parameter('lift_distance', .24).value
        require(np.isfinite(self.lift_distance) and self.lift_distance > 0.,
                'lift_distance must be positive and finite in metres')
        self.max_drop = self.declare_parameter('max_lift_drop', .13).value
        require(0. <= self.max_drop <= .13, 'max_lift_drop outside 0 to .13 m')
        topic = self.declare_parameter('detections_topic', '/centerpose/detections_depth').value
        self.coordinate_preview = self.declare_parameter('coordinate_preview', False).value
        require(not (self.coordinate_preview and self.live),
                'Coordinate preview requires execute_motion:=false')
        centerpose = self.live or topic == '/centerpose/detections_depth'
        self.use_history = centerpose and not self.coordinate_preview
        # Only use example bin geometry for offline, synthetic scenes.
        self.scene_tote = self.tote if measured or not centerpose else None
        self.mode = 'PICK, PLACE AND RETURN' if self.live else 'PREVIEW ONLY'
        self.get_logger().info(f'Place XY in base_link {self.place_xy} m, '
                               f'grasp Z offset {self.place_z_offset:.3f} m')
        if self.coordinate_preview:
            self.mode = 'COORDINATE PREVIEW ONLY'
        self.frame = self.declare_parameter('camera_frame', '').value
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.tools = StaticTransformBroadcaster(self)
        self.tools.sendTransform([self.tool_frame(s) for s in 'lr'])
        self.recent = deque(maxlen=7)
        self.detected = self.joints = self.description = self.captured = None
        self.worker = None
        self.cancel = threading.Event()
        self.motion = Motion(self, self.cancel)
        self.create_subscription(Detection3DArray, topic, self.detections, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.states, qos_profile_sensor_data)
        self.create_subscription(String, '/robot_description', self.model,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.status = self.create_publisher(String, '~/status', 10)
        self.create_service(Trigger, '~/capture', self.capture)
        self.create_service(Trigger, '~/execute', self.execute)
        self.create_service(Trigger, '~/cancel', self.stop)
        self.report(f'{self.mode}. Capture one object. Starts from ffw_topdown_init.')

    def tool_frame(self, side):
        msg = TransformStamped()
        msg.header.frame_id = f'end_effector_{side}_link'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.child_frame_id = f'topdown_gripper_{side}'
        q = msg.transform.rotation
        q.x, q.y, q.z, q.w = quat(EEF_TOOL)
        return msg

    def report(self, text):
        self.get_logger().info(text)
        self.status.publish(String(data=text))

    def model(self, msg):
        self.description = msg.data

    def detections(self, msg):
        self.recent.append(msg)
        self.detected = msg

    def states(self, msg):
        self.joints = msg

    def fresh(self, msg, label, age):
        require(msg is not None, 'Missing ' + label)
        stamp = Time.from_msg(msg.header.stamp)
        require(stamp.nanoseconds and -.1 <= (self.get_clock().now() - stamp).nanoseconds * 1e-9
                <= age, 'Stale or invalid timestamp on ' + label)
        return stamp

    def positions(self):
        msg = self.joints
        self.fresh(msg, 'joint states', .5)
        require(self.count_publishers('/joint_states') == 1, 'Expected one JointState publisher')
        pos = dict(zip(msg.name, msg.position))
        require(all(np.isfinite(pos.get(n, np.nan)) for n in self.ref), 'Invalid joint states')
        return pos

    def snapshot(self):
        msg = self.detected
        stamp = self.fresh(msg, 'depth-scaled detections', 1.5)
        require(msg.detections, 'No CenterPose detections')
        frame = self.frame or msg.header.frame_id
        require(frame, 'Empty camera frame. Specify camera_frame')
        if not self.frame:
            require(all(d.header.frame_id in ('', frame) for d in msg.detections),
                    'Conflicting detection frames')
        # Use the transform at image exposure, never the latest head pose.
        # TF often arrives one joint-state cycle after the camera. The
        # listener runs in its own callback group on the second executor thread.
        grace = Duration(seconds=.18)
        tf = self.buffer.lookup_transform('base_link', frame, stamp, timeout=grace).transform
        objects = transform_objects(msg.detections, xyz(tf.translation), rotation(tf.rotation))
        item, others = select_item(objects, self.tote, self.settings, self.arm)
        if self.use_history and len(objects) == 1 and len(self.recent) >= 3:
            # Select a real sample closest to the recent consensus in base_link.
            samples = [item]
            for old in tuple(self.recent)[:-1]:
                ts = Time.from_msg(old.header.stamp)
                if (not 0 < (stamp-ts).nanoseconds < 250000000 or len(old.detections) != 1
                        or old.header.frame_id != msg.header.frame_id
                        or old.detections[0].header.frame_id != msg.detections[0].header.frame_id
                        or not self.buffer.can_transform('base_link', frame, ts)):
                    continue
                tr = self.buffer.lookup_transform('base_link', frame, ts).transform
                objs = transform_objects(old.detections, xyz(tr.translation), rotation(tr.rotation))
                samples.append(select_item(objs, self.tote, self.settings, self.arm)[0])
            if len(samples) >= 3:
                yaws = np.array([v.grasp.yaw_candidates[0] for v in samples])
                values = np.array([np.r_[v.center, v.grasp.position, v.size] for v in samples])
                score = np.linalg.norm(values-np.median(values, axis=0), axis=1)/.012
                score += np.median(abs(np.sin(yaws[:, None]-yaws)), axis=1)/np.sin(np.deg2rad(8.))
                item = samples[int(np.argmin(score))]
        # One base_link correction for the selected cuboid and its TCP. Their
        # relative transform, the place destination and the init stay unchanged.
        item.center[0] += self.pick_x_offset
        item.grasp.position[0] += self.pick_x_offset
        if self.coordinate_preview or self.scene_tote is None:
            coordinate_heights(item, self.settings)
        if self.coordinate_preview:
            return item, [], None
        return item, others, self.scene_tote

    def available(self):
        require(self.worker is None or not self.worker.is_alive(), 'Already planning or moving')

    def capture(self, _, response):
        self.captured = None
        try:
            self.available()
            item, others, tote = self.snapshot()
            when = time.monotonic()
            if self.description:
                try:
                    hint = capture_ik(item, self.description, self.ref, self.max_drop, when+1.5)
                    if hint is not None:
                        height, yaw, pair = hint
                        self.report(f'Capture IK lift={height:.3f} m yaw={np.degrees(yaw):.1f} '
                                    f'grasp joints (deg) {np.degrees(pair[1]).round(2)}')
                    else:
                        self.report('No quick IK seed. MoveIt will search on request.')
                except (ValueError, RuntimeError) as exc:
                    self.get_logger().warn(f'Capture IK unavailable: {exc}')
            else:
                self.get_logger().warn('Coordinate captured. Waiting for /robot_description')
            response.message = item.message()
            self.captured = (item, others, tote, when)
            response.success = True
            self.report(f'{self.mode}. {response.message}. {len(others)} other detections.')
        except Exception as exc:
            response.message = str(exc)
            self.get_logger().warn(response.message)
        return response

    def execute(self, _, response):
        saved, self.captured = self.captured, None
        try:
            self.available()
            require(saved is not None, 'Capture first')
            item, others, tote, when = saved
            require(time.monotonic() - when < 20., 'Capture expired. Capture again')
            require(self.description, 'Missing /robot_description')
            current = self.positions() if self.live else dict(self.ref)
            check_init(current, self.ref)
            if not self.coordinate_preview:
                prepare_execution(item, tote, self.settings)
            self.cancel.clear()
            self.worker = threading.Thread(target=self.run, args=(current, item, others, tote),
                                           name='topdown_worker', daemon=True)
            self.worker.start()
            response.success = True
            response.message = f'{self.mode}. Planning started. See /topdown_pick/status'
        except Exception as exc:
            response.message = str(exc)
            self.get_logger().warn(response.message)
        return response

    def stop(self, _, response):
        self.captured = None
        self.cancel.set()
        response.success = True
        response.message = 'cancel requested'
        return response

    def verify_start(self, trajectory, height):
        self.motion.check()
        pos = self.positions()
        require(abs(pos['lift_joint'] - height) < .003, 'Unexpected lift position')
        jt = trajectory.joint_trajectory
        for name, target in zip(jt.joint_names, jt.points[0].positions):
            require(abs(pos[name] - target) <= .025, f'Unexpected start at {name}')

    def settle_lift(self, height):
        deadline = time.monotonic()+3.
        stable = None
        while time.monotonic() < deadline:
            self.motion.check()
            pos = self.positions()
            if abs(pos['lift_joint'] - height) <= .002:
                if stable is None:
                    stable = self.get_clock().now()
                if (self.get_clock().now()-stable).nanoseconds > 300000000:
                    check_init(pos, dict(self.ref, lift_joint=height))
                    return
            else:
                stable = None
            self.cancel.wait(.03)
        raise ValueError('Lift position not confirmed. Arm motion withheld')

    def wait_positions(self, targets, timeout=2.):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.motion.check()
            pos = self.positions()
            if all(abs(pos[n] - v) < (.002 if n == 'lift_joint' else .025)
                   for n, v in targets.items()):
                return pos
            self.cancel.wait(.025)
        raise ValueError('Controller finished but measured joints did not reach the goal')

    def execute_cycle(self, current, item, paths, height):
        now = self.positions()
        check_init(now, self.ref)
        require(all(abs(now[n] - current[n]) < .01 for n in self.ref), 'Start changed')
        side = item.side
        fk = ArmFK(self.description, side, height)
        for label, path in paths.items():
            self.verify_start(path, current['lift_joint'] if label == 'Lower column' else height)
            if label == 'Restore column':
                check_init(self.positions(), dict(self.ref, lift_joint=height))
            self.report(label)
            self.motion.run_arm(path)
            jt = path.joint_trajectory
            actual = self.wait_positions(dict(zip(jt.joint_names, jt.points[-1].positions)))
            if label == 'Lower column':
                self.settle_lift(height)
            elif label in ('Descend', 'Place'):
                # Never close or release on a failed or incomplete approach.
                target = item.grasp.position.copy()
                if label == 'Place':
                    target[:2] += self.place_xy[side] - item.center[:2]
                    target[2] += self.place_z_offset
                tcp = fk.poses([actual[n] for n in fk.names])[0][0]
                require(np.linalg.norm(tcp - target) <= .007, f'{label} TCP did not reach target')
                closing = label == 'Descend'
                self.report('Close gripper' if closing else 'Open gripper')
                self.motion.grip(side, closed=closing)
                if not closing:
                    self.wait_positions({f'gripper_{side}_joint1': 0.})
        check_init(self.wait_positions(self.ref), self.ref)
        self.report('CYCLE COMPLETE. At init with open grippers. Ready for a new capture')

    def run(self, current, item, others, tote):
        try:
            self.report(self.mode + ('. Planning approach, descent and return without scene objects'
                                     if self.coordinate_preview else
                                     '. Planning pick, high transfer, place and return to init'))
            paths, height = self.motion.plan(self.description, current, tote, item, others)
            self.motion.check()
            if not self.live or self.coordinate_preview:
                self.report('PREVIEW COMPLETE. No controller commands sent')
                return
            require(self.motion.execute.wait_for_server(timeout_sec=2.) and
                    self.motion.grippers[item.side].wait_for_server(timeout_sec=2.),
                    'Missing execution or gripper server')
            self.execute_cycle(current, item, paths, height)
        except Exception as exc:
            if self.context.ok():
                self.report(f'Stopped. {exc}')
                self.get_logger().error(str(exc))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PickServer()
        executor = MultiThreadedExecutor(num_threads=3)
        try:
            rclpy.spin(node, executor=executor)
        finally:
            executor.shutdown(timeout_sec=2.)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.cancel.set()
            if node.worker:
                node.worker.join(timeout=2.)
            node.destroy_node()
        rclpy.try_shutdown()

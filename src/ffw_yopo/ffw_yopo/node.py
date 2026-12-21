"""ZED RGB -> optical-frame 3D detections and annotated images."""
from collections import OrderedDict, deque
from threading import Event, Lock
import json
import os
import sys
import time

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose

from .geometry import TARGETS, rectified_matrix
from .inference import ASSETS, Predictor
from .visualization import draw, rpy_degrees
from .tabletop import Tabletop
from .selection import Selection
from .tracking import Tracker
from .transport import decode_depth


def verify_boxes(poses, pending, pairs):
    """Only two measured faces can corroborate a sub-threshold RGB box."""
    visible = list(poses)
    verified = list(pairs[:len(poses)])
    for raw, (pose, reason) in zip(pending, pairs[len(poses):], strict=True):
        if pose is not None and reason == 'box+faces':
            visible.append(raw)
            verified.append((pose, 'box+verified'))
    # A recovered box belongs at its image position, not at the end of the table.
    order = sorted(range(len(visible)), key=lambda index: visible[index].bbox[0])
    return [visible[i] for i in order], [verified[i] for i in order]


def display_poses(poses, pairs):
    """Keep the original detection order even when depth fails for an object."""
    visible, tags = [], []
    for raw, (pose, status) in zip(poses, pairs, strict=True):
        if pose is None:
            visible.append(raw)
            tags.append('RGB')
        else:
            visible.append(pose)
            tags.append({'box+prior': 'PRIOR', 'box+faces': 'FACES',
                         'box+verified': 'FACES*', 'axial': 'AXIAL'}[status])
    return visible, tags


def make_detections(header, poses):
    msg = Detection3DArray(header=header)
    for pose in poses:
        det = Detection3D(header=header)
        if pose.track_id:
            det.id = str(pose.track_id)
        center = det.bbox.center
        center.position.x, center.position.y, center.position.z = map(float, pose.position)
        q = center.orientation
        q.x, q.y, q.z, q.w = map(float, Rotation.from_matrix(pose.rotation).as_quat())
        det.bbox.size.x, det.bbox.size.y, det.bbox.size.z = map(float, pose.size)
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id = pose.label
        result.hypothesis.score = pose.score
        result.pose.pose = center
        det.results.append(result)
        msg.detections.append(det)
    return msg


def split_by_class(msg):
    """Route a single depth result without filtering the full-scene stream."""
    groups = {name: Detection3DArray(header=msg.header) for name in TARGETS.values()}
    for det in msg.detections:
        if len(det.results) == 1 and det.header == msg.header:
            name = det.results[0].hypothesis.class_id
            if name in groups:
                groups[name].detections.append(det)
    return groups


class YopoNode(Node):
    def __init__(self):
        super().__init__('yopo')
        cv2.setNumThreads(1)
        score = self.declare_parameter('threshold', 0.30).value
        fp16 = self.declare_parameter('fp16', True).value
        self.get_logger().info(f'Loading HouseCat6D Swin-L, threshold={score}, fp16={fp16}')
        input_width = self.declare_parameter('input_width', 640).value
        cuda_graph = self.declare_parameter('cuda_graph', False).value
        stabilize = self.declare_parameter('stabilize', False).value
        self.selection = Selection(score) if stabilize else None
        self.tracker = Tracker() if stabilize else None
        self.use_depth = self.declare_parameter('depth_check', False).value
        minimum = self.selection.minimum if stabilize else score
        if self.use_depth and stabilize:
            minimum *= .5
        self.predictor = Predictor(minimum, fp16, input_width, cuda_graph)
        self.bridge = CvBridge()
        self.info = None
        self.times = deque(maxlen=30)
        self.timings = deque(maxlen=30)
        self.last_frame = time.monotonic()
        self.last_report = 0.
        self.dets = self.create_publisher(Detection3DArray, '/yopo/detections', 2)
        self.vis = self.create_publisher(Image, '/yopo/image_visualized', 1)
        # Single-threaded inference with KEEP_LAST(1) avoids stale backlogs.
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, 'camera_info', self.on_info, qos)
        compressed = self.declare_parameter('compressed_input', False).value
        stream_type = CompressedImage if compressed else Image
        self.create_subscription(stream_type, 'image', self.on_image, qos)
        if self.use_depth:
            self.depths = OrderedDict()
            self.lock = Lock()
            self.tabletop = Tabletop()
            self.depth_group = MutuallyExclusiveCallbackGroup()
            self.create_subscription(stream_type, '/zed/zed_node/depth/depth_registered',
                                     self.on_depth, QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT),
                                     callback_group=self.depth_group)
            self.corrected = self.create_publisher(
                Detection3DArray, '/yopo/detections_depth', 2)
            self.by_class = {
                label: self.create_publisher(Detection3DArray, f'/yopo/{label}/detections_depth', 1)
                for label in TARGETS.values()
            }
            self.compressed = self.create_publisher(
                CompressedImage, '/yopo/image_depth_visualized/compressed', 1)
            self.status = self.create_publisher(String, '/yopo/depth_status', 5)
            self.corrected_vis = self.create_publisher(
                Image, '/yopo/image_depth_visualized', 1)
        self.create_timer(5., self.check_input)
        self.get_logger().info('Ready for live rectified RGB and CameraInfo')

    def on_info(self, msg):
        self.info = msg

    def check_input(self):
        if time.monotonic() - self.last_frame >= 5.:
            self.get_logger().warning('Waiting for RGB frames and matching calibrated CameraInfo')

    @staticmethod
    def _stamp(msg):
        return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

    def on_depth(self, msg):
        with self.lock:
            self.depths[self._stamp(msg)] = msg
            while len(self.depths) > 12:
                self.depths.popitem(last=False)

    def depth_output(self, msg, image, poses, k, fps, ms):
        with self.lock:
            depth = self.depths.pop(self._stamp(msg), None)
        reason = None
        if depth is None:
            reason = 'unmatched_stamp'
        elif depth.header.frame_id != msg.header.frame_id:
            reason = 'frame_mismatch'
        elif isinstance(depth, CompressedImage):
            try:
                z = decode_depth(depth)
                if z.shape != image.shape[:2]:
                    reason = 'unregistered_depth'
            except (ValueError, cv2.error):
                reason = 'bad_encoding'
        elif depth.width != msg.width or depth.height != msg.height:
            reason = 'unregistered_depth'
        elif depth.encoding not in ('32FC1', '16UC1'):
            reason = 'bad_encoding'
        rejected_candidates = []
        if reason:
            pairs = [(None, reason) for _ in poses]
        else:
            if not isinstance(depth, CompressedImage):
                z = self.bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough')
                if depth.encoding == '16UC1':
                    z = z.astype('float32') * .001
            pending = self.selection.pending if self.selection else []
            candidates = poses + pending
            pairs = self.tabletop.apply(candidates, z, k) if candidates else []
            if pending:
                rejected_candidates = [reason for _, reason in pairs[len(poses):]
                                       if reason != 'box+faces']
                poses, pairs = verify_boxes(poses, pending, pairs)
        if self.tracker:
            pairs = [(self.tracker.smooth(p) if p is not None else None, status)
                     for p, status in pairs]
        geometry_done = time.monotonic()
        refined, log, states = [], [], []
        for i, (raw, (pose, status)) in enumerate(zip(poses, pairs), 1):
            shown = raw if pose is None else pose
            states.append(dict(index=i, track_id=raw.track_id, label=raw.label, score=raw.score,
                               xyz_m=shown.position.tolist(), rpy_deg=rpy_degrees(shown).tolist(),
                               rgb_detection=status != 'box+verified', accepted=pose is not None,
                               reason=status, raw_z=float(raw.position[2]),
                               refined_z=float(pose.position[2]) if pose else None))
            if pose is None:
                log.append(f'{i}.{raw.label} RAW({status})')
            else:
                refined.append(pose)
                log.append(f'{i}.{raw.label} {status} z={raw.position[2]:.3f}'
                           f'->{pose.position[2]:.3f}m')
        corrected = make_detections(msg.header, refined)
        self.corrected.publish(corrected)
        # Empty groups clear previous targets when an object leaves the scene.
        for label, group in split_by_class(corrected).items():
            self.by_class[label].publish(group)
        self.status.publish(String(data=json.dumps(dict(
            stamp_ns=str(self._stamp(msg)), frame_id=msg.header.frame_id, objects=states,
            unconfirmed_boxes=rejected_candidates))))
        visible, tags = display_poses(poses, pairs)
        vis = draw(image, k, visible, fps, ms, tags)
        self.corrected_vis.publish(self.bridge.cv2_to_imgmsg(
            vis, encoding='bgr8', header=msg.header))
        if self.compressed.get_subscription_count():
            ok, data = cv2.imencode('.jpg', vis, [cv2.IMWRITE_JPEG_QUALITY, 88])
            if ok:
                self.compressed.publish(CompressedImage(
                    header=msg.header, format='bgr8; jpeg compressed bgr8', data=data.tobytes()))
        if self.last_frame - self.last_report >= 2.:
            self.get_logger().info(f'Depth accepted {len(refined)}/{len(poses)} '
                                   + ' '.join(log))
        return geometry_done

    def on_image(self, msg):
        if self.info is None:
            return
        if not msg.header.frame_id or msg.header.frame_id != self.info.header.frame_id:
            self.get_logger().warning('Image/CameraInfo frame mismatch', throttle_duration_sec=3.)
            return
        start = time.monotonic()
        try:
            if isinstance(msg, CompressedImage):
                image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
                if image is None:
                    raise ValueError('Invalid compressed RGB')
            else:
                image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            k = rectified_matrix(self.info, image.shape[1], image.shape[0])
        except (ValueError, RuntimeError, cv2.error, CvBridgeError) as exc:
            self.get_logger().warning(f'Bad RGB input: {exc}', throttle_duration_sec=3.)
            return
        before_predict = time.monotonic()
        poses, ms = self.predictor.predict(image, k)
        if self.selection:
            stamp = self._stamp(msg)
            poses = self.selection.select(poses, stamp)
            combined = self.tracker.assign(poses + self.selection.pending, stamp, msg.header.frame_id)
            self.selection.pending = combined[len(poses):]
            poses = combined[:len(poses)]
        self.dets.publish(make_detections(msg.header, poses))
        self.last_frame = time.monotonic()
        if self.times and self.last_frame - self.times[-1] > 2.:
            self.times.clear()
        self.times.append(self.last_frame)
        fps = (len(self.times) - 1) / max(self.times[-1] - self.times[0], 1e-6)
        if not self.use_depth or self.vis.get_subscription_count():
            overlay = draw(image, k, poses, fps, ms)
            self.vis.publish(self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8', header=msg.header))
        before_depth = time.monotonic()
        geometry_done = before_depth
        if self.use_depth:
            geometry_done = self.depth_output(msg, image, poses, k, fps, ms)
        total = (time.monotonic() - start) * 1000
        rgb_ms = (before_predict-start) * 1000
        depth_ms = (geometry_done-before_depth) * 1000
        self.timings.append((rgb_ms, ms, depth_ms, total-rgb_ms-ms-depth_ms, total))
        if self.last_frame - self.last_report >= 2.:
            average = [sum(values)/len(values) for values in zip(*self.timings)]
            self.get_logger().info('Mean ms input=%.1f model=%.1f depth=%.1f '
                                   'render+publish=%.1f total=%.1f' % tuple(average))
            best = ' '.join(f'{c}={p:.3f}' for c, p in self.predictor.best.items())
            names = ' '.join(f'{p.label}({p.score:.2f}, z={p.position[2]:.3f}m)' for p in poses)
            self.get_logger().info(
                f'{fps:.1f} FPS / {ms:.1f} ms / {len(poses)} detections {names} | max {best}')
            self.last_report = self.last_frame


def main():
    import signal
    import rclpy
    from rclpy.executors import ExternalShutdownException
    python = ASSETS / 'venv/bin/python'
    if not python.exists():
        raise RuntimeError('Run src/ffw_yopo/scripts/install.sh in the Isaac ROS container')
    if os.path.abspath(sys.prefix) != str(python.parent.parent):
        os.environ['PYTHONNOUSERSITE'] = '1'
        os.execv(str(python), [str(python), '-m', 'ffw_yopo.node', *sys.argv[1:]])
    from rclpy.signals import SignalHandlerOptions
    # Let Ctrl+C unwind the executor before destroying the ROS publishers.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = YopoNode()
        stopping = Event()

        def stop(_signal, _frame):
            stopping.set()

        signal.signal(signal.SIGINT, stop)
        signal.signal(signal.SIGTERM, stop)
        with MultiThreadedExecutor(num_threads=2) as executor:
            executor.add_node(node)
            try:
                while rclpy.ok() and not stopping.is_set():
                    executor.spin_once(timeout_sec=.1)
            finally:
                executor.remove_node(node)
                # Jazzy may destroy its guard before joining the callback pool.
                # Drain submitted work first, while the node and guard are valid.
                pool = getattr(executor, '_executor', None)
                if pool is not None:
                    pool.shutdown(wait=True)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

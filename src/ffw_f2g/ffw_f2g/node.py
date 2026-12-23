"""Exact-time, latest-only ZED preview. All output stays on a dedicated topic."""
from collections import deque
from threading import Event, Lock, Thread
from time import perf_counter

import cv2
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from message_filters import Subscriber, TimeSynchronizer
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection3DArray

from ffw_yopo.geometry import rectified_matrix
from ffw_yopo.detections import make_detections
from ffw_yopo.tracking import Tracker
from ffw_yopo.visualization import draw

from .inference import F2GPredictor


def unpack(bridge, image, depth, info):
    if not image.header == depth.header == info.header or not image.header.frame_id:
        raise ValueError('RGB, registered depth and calibration headers must match')
    if (image.width, image.height) != (depth.width, depth.height):
        raise ValueError('Unregistered depth resolution')
    if depth.encoding not in ('32FC1', '16UC1'):
        raise ValueError(f'Unsupported depth encoding {depth.encoding}')
    k = rectified_matrix(info, image.width, image.height)
    return (bridge.imgmsg_to_cv2(image, 'bgr8'), bridge.imgmsg_to_cv2(depth), k,
            .001 if depth.encoding == '16UC1' else 1.)


class Preview(Node):
    def __init__(self):
        super().__init__('f2g_preview')
        self.predictor = F2GPredictor(
            self.declare_parameter('weights', '').value,
            self.declare_parameter('threshold', .45).value,
            self.declare_parameter('batch', True).value,
            self.declare_parameter('labels', '').value,
            self.declare_parameter('fp16', True).value,
            self.declare_parameter('crop_size', 336).value)
        self.bridge = CvBridge()
        self.tracker = Tracker(max_age_ns=2_000_000_000)
        self.overlay = self.create_publisher(Image, '/f2g_preview/instances', 1)
        self.visual = self.create_publisher(Image, '/f2g_preview/poses', 1)
        self.times = deque(maxlen=20)
        self.output = self.create_publisher(Detection3DArray, '/f2g_preview/detections', 2)
        self.lock = Lock()
        self.ready = Event()
        self.pending = None
        self.skipped = 0
        streams = [Subscriber(self, typ, topic, qos_profile=qos_profile_sensor_data)
                   for typ, topic in ((Image, 'image'), (Image, 'depth'), (CameraInfo, 'info'))]
        self.sync = TimeSynchronizer(streams, 5)
        self.sync.registerCallback(self.receive)
        self.get_logger().info(f'F2G ready, {len(self.predictor.classes)} segmentation classes')

    def receive(self, image, depth, info):
        with self.lock:
            if self.pending is not None:
                self.skipped += 1
            self.pending = image, depth, info
            self.ready.set()

    def show_instances(self, result, header):
        if self.overlay.get_subscription_count():
            overlay = result.plot(line_width=2)
            self.overlay.publish(self.bridge.cv2_to_imgmsg(overlay, 'bgr8', header=header))

    def process(self):
        while rclpy.ok():
            if not self.ready.wait(.2):
                continue
            with self.lock:
                image, depth, info = self.pending
                self.pending = None
                self.ready.clear()
            start = perf_counter()
            inputs = None
            try:
                inputs = unpack(self.bridge, image, depth, info)
                poses, stats = self.predictor.predict(
                    *inputs, on_segment=lambda result: self.show_instances(result, image.header))
                for reason in stats['rejected']:
                    self.get_logger().warning(reason)
            except (ValueError, CvBridgeError, cv2.error) as exc:
                self.get_logger().warning(str(exc))
                poses, stats = [], {}
            stamp = image.header.stamp.sec * 10**9 + image.header.stamp.nanosec
            poses = self.tracker.assign(poses, stamp, image.header.frame_id)
            if not rclpy.ok():
                break
            self.output.publish(make_detections(image.header, poses))
            ms = (perf_counter() - start) * 1000
            self.times.append(perf_counter())
            if self.visual.get_subscription_count() and inputs is not None:
                fps = (len(self.times)-1) / max(self.times[-1]-self.times[0], 1e-6)
                view = draw(inputs[0], inputs[2], sorted(poses, key=lambda p: p.track_id),
                            fps, ms, mode='F2G-Pose | 6DoF')
                self.visual.publish(self.bridge.cv2_to_imgmsg(view, 'bgr8', header=image.header))
            self.get_logger().info(
                f'{stamp} count={len(poses)} skipped={self.skipped} total_ms={ms:.1f} {stats}',
                throttle_duration_sec=2.)


def main():
    rclpy.init()
    node = Preview()

    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass
        finally:
            rclpy.try_shutdown()

    thread = Thread(target=spin)
    thread.start()
    try:
        node.process()
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()
        thread.join()
        node.predictor.close()
        node.destroy_node()


if __name__ == '__main__':
    main()

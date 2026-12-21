"""Opt-in ROS wiring test with a COCO image on an isolated test domain."""
import os
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection3DArray

if os.getenv('ROS_DOMAIN_ID') != '116':
    raise RuntimeError('Use a separate ROS_DOMAIN_ID=116 for this test')
assets = Path('isaac_ros_assets/yopo/test')
img = cv2.imread(str(assets / '000000000283.jpg'))
assert img is not None
bridge = CvBridge()
rclpy.init()
node = rclpy.create_node('yopo_test_input')
rgb = node.create_publisher(Image, '/yopo_test/image', 1)
infos = node.create_publisher(CameraInfo, '/yopo_test/camera_info', 1)
dets, overlays = {}, {}


def key(m):
    assert m.header.frame_id == 'test_optical'
    return m.header.stamp.sec * 10**9 + m.header.stamp.nanosec


node.create_subscription(Detection3DArray, '/yopo/detections',
                         lambda m: dets.update({key(m): m}), 2)
node.create_subscription(Image, '/yopo/image_visualized',
                         lambda m: overlays.update({key(m): m}), 2)
for count in [1, 2, 0]:
    frame = np.hstack([img] * count) if count else np.zeros((720, 1280, 3), np.uint8)
    h, w = frame.shape[:2]
    frame = cv2.cvtColor(frame, cv2.COLOR_BGR2BGRA)
    msg = bridge.cv2_to_imgmsg(frame, encoding='bgra8')
    msg.header.frame_id = 'test_optical'
    info = CameraInfo(width=w, height=h)
    info.p = [540., 0., w / 2, 0., 0., 540., h / 2, 0., 0., 0., 1., 0.]
    dets.clear()
    overlays.clear()
    sent = set()
    start = time.monotonic()
    last = 0
    while time.monotonic() - start < 16:
        if time.monotonic() - last > .1:
            msg.header.stamp = node.get_clock().now().to_msg()
            info.header = msg.header
            sent.add(key(msg))
            infos.publish(info)
            rgb.publish(msg)
            last = time.monotonic()
        rclpy.spin_once(node, timeout_sec=.03)
        matches = sent & dets.keys() & overlays.keys()
        if len(matches) >= 5:
            break
    assert len(matches) >= 5, 'Missing timestamp-matched output'
    stamp = max(matches)
    out = bridge.imgmsg_to_cv2(overlays[stamp], desired_encoding='bgr8')
    assert out.shape == (h, w, 3)
    assert cv2.imwrite(str(assets / f'ros_{count}.png'), out)
    print(count, 'copies, paired frames', len(matches), 'labels + scores',
          [(d.results[0].hypothesis.class_id, d.results[0].hypothesis.score)
           for d in dets[stamp].detections], flush=True)
    for stamp in matches:
        assert [d.results[0].hypothesis.class_id for d in dets[stamp].detections] == [
            'bottle'] * count
node.destroy_node()
rclpy.shutdown()

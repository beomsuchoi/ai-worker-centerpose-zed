"""Exercise the ROS callback with simulated model/depth results, without CUDA or a robot."""
from collections import deque
import json
from threading import Lock
import time
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
from cv_bridge import CvBridge
import numpy as np
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Header

from ffw_yopo.geometry import Pose, TARGETS
from ffw_yopo.node import YopoNode, split_by_class, verify_boxes


def test_one_inference_all_classes_and_empty_followup():
    header = Header(frame_id='left_optical')
    header.stamp.sec = 12
    bridge = CvBridge()
    rgb = bridge.cv2_to_imgmsg(np.zeros((720, 1280, 3), np.uint8), 'bgr8', header=header)
    depth = bridge.cv2_to_imgmsg(np.ones((720, 1280), np.float32), '32FC1', header=header)
    info = CameraInfo(header=header, width=1280, height=720)
    info.p = [720., 0., 640., 0., 0., 720., 360., 0., 0., 0., 1., 0.]
    labels = ['bottle', 'box', 'can', 'bottle', 'box', 'can', 'bottle']
    poses = [Pose(name, .85, np.eye(3), np.array([.15*(i-3), 0., .8]),
                  np.array([.07, .15, .08]), np.array([180+i*140, 260, 250+i*140, 440]))
             for i, name in enumerate(labels)]
    node = SimpleNamespace(
        bridge=bridge, info=info, predictor=Mock(), selection=None, tracker=None, use_depth=True,
        times=deque(), timings=deque(), last_report=time.monotonic(), lock=Lock(),
        depths={YopoNode._stamp(rgb): depth}, _stamp=YopoNode._stamp, tabletop=Mock(),
        dets=Mock(), vis=Mock(), status=Mock(), corrected=Mock(), corrected_vis=Mock(),
        compressed=Mock(), by_class={name: Mock() for name in TARGETS.values()})
    node.depth_output = lambda *args: YopoNode.depth_output(node, *args)
    node.predictor.predict.return_value = poses, 80.
    node.tabletop.apply.return_value = [(p, 'box+faces' if p.label == 'box' else 'axial')
                                       for p in poses]
    YopoNode.on_image(node, rgb)
    node.predictor.predict.assert_called_once()
    node.tabletop.apply.assert_called_once()
    for pub in (node.dets, node.corrected):
        msg = pub.publish.call_args.args[0]
        assert msg.header == header
        assert [d.results[0].hypothesis.class_id for d in msg.detections] == labels
    for label, pub in node.by_class.items():
        msg = pub.publish.call_args.args[0]
        assert msg.header == header and len(msg.detections) == labels.count(label)
        assert all(d.results[0].hypothesis.class_id == label for d in msg.detections)
    jpeg = node.compressed.publish.call_args.args[0]
    assert jpeg.header == header
    assert cv2.imdecode(np.frombuffer(jpeg.data, np.uint8), 1).shape == (720, 1280, 3)
    rows = json.loads(node.status.publish.call_args.args[0].data)['objects']
    assert [r['label'] for r in rows] == labels
    assert [r['index'] for r in rows] == list(range(1, 8))
    # A failed depth match still draws all seven RGB objects, but clears every class topic.
    rgb.header.stamp.sec += 1
    YopoNode.on_image(node, rgb)
    assert node.predictor.predict.call_count == 2
    assert len(node.dets.publish.call_args.args[0].detections) == 7
    assert all(not p.publish.call_args.args[0].detections for p in node.by_class.values())
    rows = json.loads(node.status.publish.call_args.args[0].data)['objects']
    assert len(rows) == 7 and not any(r['accepted'] for r in rows)
    assert all(r['reason'] == 'unmatched_stamp' for r in rows)
    assert all(not group.detections for group in split_by_class(node.corrected.publish.call_args.args[0]).values())



def test_recovered_box_has_matching_left_to_right_index():
    def obj(label, x):
        return SimpleNamespace(label=label, bbox=[x, 100, x + 30, 250])

    left, box, right = obj('bottle', 20), obj('box', 90), obj('bottle', 200)
    poses, pairs = verify_boxes([left, right], [box], [
        (left, 'axial'), (None, 'few_depth_pixels'), (box, 'box+faces')])
    assert poses == [left, box, right]
    assert pairs == [(left, 'axial'), (box, 'box+verified'), (None, 'few_depth_pixels')]

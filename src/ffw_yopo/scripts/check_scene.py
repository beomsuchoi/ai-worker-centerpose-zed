"""Verify simultaneous YOPO outputs and the exact image/metadata pair used by Task UI."""
import argparse
from collections import Counter
import json
import time

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from vision_msgs.msg import Detection3DArray

from ffw_yopo.geometry import TARGETS
from ffw_yopo.node import split_by_class


def check(batch):
    scene, image, status = batch['scene'], batch['jpeg'], batch['status']
    assert scene.header == image.header
    assert scene.header.frame_id and scene.header.frame_id == status['frame_id']
    assert cv2.imdecode(np.frombuffer(image.data, np.uint8), cv2.IMREAD_COLOR) is not None
    groups = split_by_class(scene)
    assert sum(len(g.detections) for g in groups.values()) == len(scene.detections)
    for label, expected in groups.items():
        assert batch[label] == expected, f'wrong class, order or header for {label}'
    accepted = [obj for obj in status['objects'] if obj['accepted']]
    for obj, detection in zip(accepted, scene.detections, strict=True):
        h = detection.results[0].hypothesis
        assert h.class_id == obj['label'] and h.score == obj['score']
        p = detection.bbox.center.position
        assert np.allclose(obj['xyz_m'], [p.x, p.y, p.z])
    return tuple(len(groups[label].detections) for label in TARGETS.values())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=100)
    args = parser.parse_args()
    if args.frames < 1:
        parser.error('frames must be positive')
    rclpy.init()
    node = rclpy.create_node('check_yopo_scene')
    pending = {}
    counts = Counter()
    displayed = Counter()

    def callback(key, msg):
        if key == 'status':
            msg = json.loads(msg.data)
            stamp = int(msg['stamp_ns'])
        else:
            t = msg.header.stamp
            stamp = t.sec * 10**9 + t.nanosec
        batch = pending.setdefault(stamp, {})
        batch[key] = msg
        if len(batch) == 3 + len(TARGETS):
            counts[check(batch)] += 1
            rows = batch['status']['objects']
            displayed[tuple(sum(o['label'] == c for o in rows) for c in TARGETS.values())] += 1
            del pending[stamp]
        while len(pending) > 12:
            pending.pop(next(iter(pending)))

    def subscribe(key, kind, suffix):
        node.create_subscription(kind, '/yopo/' + suffix, lambda m: callback(key, m), 5)

    subscribe('scene', Detection3DArray, 'detections_depth')
    subscribe('jpeg', CompressedImage, 'image_depth_visualized/compressed')
    subscribe('status', String, 'depth_status')
    for label in TARGETS.values():
        subscribe(label, Detection3DArray, f'{label}/detections_depth')
    end = time.monotonic() + max(15., args.frames * .4)
    try:
        while sum(counts.values()) < args.frames and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.25)
        print('order', tuple(TARGETS.values()), 'matched frames', sum(counts.values()))
        print('shown in UI', displayed)
        print('depth verified', counts)
        if sum(counts.values()) < args.frames:
            raise SystemExit('Insufficient paired messages')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

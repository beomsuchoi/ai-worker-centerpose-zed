#!/usr/bin/env python3
"""Measure published detection frequency, not accuracy against ground truth."""
import argparse
from collections import Counter
from time import monotonic

import numpy as np
import rclpy
from vision_msgs.msg import Detection3DArray


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--frames', type=int, default=100)
    parser.add_argument('--timeout', type=float, default=55.)
    args = parser.parse_args()
    if args.frames < 2:
        parser.error('at least 2 frames required')
    rclpy.init()
    node = rclpy.create_node('yopo_measure')
    frames = []
    node.create_subscription(Detection3DArray, '/yopo/detections',
                             lambda msg: frames.append((monotonic(), msg)), 20)
    try:
        end = monotonic() + args.timeout
        while len(frames) < args.frames and monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.25)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if len(frames) < 2:
        raise SystemExit('Insufficient detection arrays received')
    fps = (len(frames) - 1) / (frames[-1][0] - frames[0][0])
    print(f'{len(frames)} frames, {fps:.2f} FPS, {frames[0][1].header.frame_id}')
    rows = [[(d.results[0].hypothesis.class_id, d.results[0].hypothesis.score,
              d.bbox.center.position) for d in msg.detections if d.results]
            for _, msg in frames]
    print('Class combinations:', Counter(tuple(sorted(t[0] for t in row)) for row in rows))
    for name in ('bottle', 'can', 'box'):
        by_frame = [[t for t in row if t[0] == name] for row in rows]
        found = [t for group in by_frame for t in group]
        if not found:
            print(name, '0 frames')
            continue
        scores = [t[1] for t in found]
        print(name, 'frames with detection', sum(bool(g) for g in by_frame),
              'instances', len(found), 'median score', round(float(np.median(scores)), 3))
        if all(len(group) <= 1 for group in by_frame):
            xyz = np.array([[v.x, v.y, v.z] for _, _, v in found])
            print('  median XYZ (m)', np.median(xyz, axis=0).round(4),
                  'std (mm)', (xyz.std(axis=0) * 1000).round(2))


if __name__ == '__main__':
    main()

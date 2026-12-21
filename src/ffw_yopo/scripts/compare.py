#!/usr/bin/env python3
"""Compare raw and refined streams at identical source timestamps in a static scene."""
import argparse
from collections import Counter
import time

import numpy as np
import rclpy
from scipy.spatial.transform import Rotation
from vision_msgs.msg import Detection3DArray


def record(output, msg):
    t = msg.header.stamp
    output[t.sec * 10**9 + t.nanosec] = msg.detections


def report(label, rows):
    if not rows:
        return
    poses = [item.bbox.center for _, item in rows]
    xyz = np.array([[p.position.x, p.position.y, p.position.z] for p in poses])
    rotations = Rotation.from_quat([[q.x, q.y, q.z, q.w]
                                    for q in (p.orientation for p in poses)])
    angles = np.rad2deg((rotations[1:] * rotations[:-1].inv()).magnitude()) if len(rows)>1 else []
    continuous = np.diff([i for i, _ in rows]) == 1
    print(f'  {label}: n={len(rows)} median XYZ m={np.median(xyz, axis=0).round(4)}'
          f' std mm={(1000*xyz.std(axis=0)).round(2)}')
    if continuous.any():
        print('    consecutive rotation deg [median p95 max]',
              np.percentile(angles[continuous], [50, 95, 100]).round(2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--frames', type=int, default=100)
    parser.add_argument('--timeout', type=float, default=60.)
    args = parser.parse_args()
    if args.frames < 2:
        parser.error('need at least two frames')
    rclpy.init()
    node = rclpy.create_node('yopo_compare')
    raw, refined = {}, {}
    node.create_subscription(Detection3DArray, '/yopo/detections',
                             lambda msg: record(raw, msg), 20)
    node.create_subscription(Detection3DArray, '/yopo/detections_depth',
                             lambda msg: record(refined, msg), 20)
    started = None
    end = time.monotonic() + args.timeout
    try:
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.25)
            keys = raw.keys() & refined.keys()
            if keys and started is None:
                started = time.monotonic()
            if len(keys) >= args.frames:
                break
        duration = time.monotonic() - started if started else 0.
    finally:
        node.destroy_node()
        rclpy.shutdown()
    keys = sorted(raw.keys() & refined.keys())
    if len(keys) < 2 or not duration:
        raise SystemExit('Run the node with depth_check:=true')
    print(f'{len(keys)} timestamp pairs, {(len(keys)-1)/duration:.2f} FPS')
    for label, stream in [('RGB', raw), ('depth', refined)]:
        combinations = Counter(tuple(sorted(d.results[0].hypothesis.class_id
                                             for d in stream[stamp] if d.results))
                               for stamp in keys)
        print(label, 'frame counts', combinations)
    for name in ('bottle', 'box', 'can'):
        pairs = []
        counts = np.zeros(2, dtype=int)
        for i, stamp in enumerate(keys):
            a, b = [[d for d in stream[stamp] if d.results and
                     d.results[0].hypothesis.class_id == name] for stream in (raw, refined)]
            counts += [len(a), len(b)]
            # No attempt to track multiple same-class objects in this check.
            if (len(a) == len(b) == 1 and
                    a[0].results[0].hypothesis.score == b[0].results[0].hypothesis.score):
                pairs.append((i, a[0], b[0]))
        print(name, 'instances [RGB depth]', counts)
        report('RGB', [(i, a) for i, a, _ in pairs])
        report('depth', [(i, b) for i, _, b in pairs])


if __name__ == '__main__':
    main()

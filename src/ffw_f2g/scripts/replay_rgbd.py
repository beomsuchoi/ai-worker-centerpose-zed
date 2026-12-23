"""Replay every recorded frame and measure local ROS receipt without replay drops."""
import argparse
import json
from pathlib import Path
from time import perf_counter

import numpy as np
import rclpy
import torch
from std_msgs.msg import Header
from vision_msgs.msg import Detection3DArray

from ffw_yopo.detections import make_detections
from ffw_yopo.tracking import Tracker


def read(path):
    with np.load(path) as data:
        return {key: data[key] for key in data.files}


class Replay:
    def __init__(self, args):
        self.node = rclpy.create_node('rgbd_replay')
        self.tracker = Tracker()
        self.receipt = None
        self.publishers = {}
        self.yopo = args.backend == 'yopo'
        if self.yopo:
            from ffw_yopo.inference import Predictor
            from ffw_yopo.tabletop import Tabletop
            self.model = Predictor(.30, True, 416, True)
            self.table = Tabletop()
            topics = ['yopo', 'depth']
        else:
            from ffw_f2g.inference import F2GPredictor
            self.model = F2GPredictor(args.weights, args.threshold, args.batch, args.labels,
                                      args.fp16, args.crop_size)
            topics = ['f2g']
        for topic in topics:
            name = '/f2g_preview/replay/' + topic
            self.publishers[topic] = self.node.create_publisher(Detection3DArray, name, 2)
            self.node.create_subscription(Detection3DArray, name, self.receive, 2)

    def receive(self, msg):
        self.receipt = perf_counter(), msg

    def publish(self, name, header, poses, start):
        msg = make_detections(header, poses)
        self.receipt = None
        before = perf_counter()
        self.publishers[name].publish(msg)
        rclpy.spin_once(self.node, timeout_sec=2.)
        if self.receipt is None:
            raise TimeoutError(f'No local ROS receipt for {name}')
        end, received = self.receipt
        if received != msg:
            raise RuntimeError('ROS message mismatch')
        objects = []
        for pose in poses:
            objects.append(dict(label=pose.label, id=pose.track_id, score=pose.score,
                                bbox=pose.bbox.tolist(), position=pose.position.tolist(),
                                size=pose.size.tolist(), rotation=pose.rotation.tolist()))
        return dict(objects=objects, ros_ms=(end-before)*1000, total_ms=(end-start)*1000)

    def frame(self, data):
        stamp, frame = int(data['stamp']), str(data['frame'])
        header = Header(frame_id=frame)
        header.stamp.sec, header.stamp.nanosec = divmod(stamp, 10**9)
        bgr, depth, k = data['bgr'], data['depth'], data['k']
        row = dict(stamp=stamp, frame=frame)
        start = perf_counter()
        if self.yopo:
            poses, row['model_ms'] = self.model.predict(bgr, k)
            poses = self.tracker.assign(poses, stamp, frame)
            row['yopo'] = self.publish('yopo', header, poses, start)
            before = perf_counter()
            pairs = self.table.apply(poses, depth, k) if poses else []
            row['refine_ms'] = (perf_counter()-before)*1000
            row['rejected'] = [reason for p, reason in pairs if p is None]
            valid = [p for p, _ in pairs if p is not None]
            row['depth'] = self.publish('depth', header, valid, start)
        else:
            poses, timing = self.model.predict(bgr, depth, k, 1.)
            row.update(timing)
            poses = self.tracker.assign(poses, stamp, frame)
            row['f2g'] = self.publish('f2g', header, poses, start)
        return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('backend', choices=['yopo', 'f2g'])
    parser.add_argument('folder', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--labels', default='')
    parser.add_argument('--threshold', type=float, default=.30)
    parser.add_argument('--weights')
    parser.add_argument('--batch', action='store_true')
    parser.add_argument('--fp16', action='store_true')
    parser.add_argument('--crop-size', type=int, default=336)
    parser.add_argument('--limit', type=int)
    args = parser.parse_args()
    paths = sorted(args.folder.glob('*.npz'))[:args.limit]
    if not paths:
        parser.error('No recorded frames')
    rclpy.init()
    replay = Replay(args)
    sample = read(paths[0])
    for _ in range(5):
        replay.frame(sample)
    replay.tracker = Tracker()
    if replay.yopo:
        replay.table.table = None
    torch.cuda.reset_peak_memory_stats()
    start = perf_counter()
    with args.output.open('x') as output:
        for path in paths:
            row = replay.frame(read(path))
            output.write(json.dumps(row) + '\n')
    print(json.dumps(dict(frames=len(paths), elapsed_s=perf_counter()-start,
                          peak_allocated_mib=torch.cuda.max_memory_allocated()/2**20,
                          peak_reserved_mib=torch.cuda.max_memory_reserved()/2**20)))
    if not replay.yopo:
        replay.model.close()
    replay.node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

"""Measure stationary targets in replay_rgbd JSONL using fixed reference boxes."""
import argparse
from collections import defaultdict
import json
from pathlib import Path

import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial.transform import Rotation

from ffw_yopo.selection import overlap


def associate(objects, targets):
    matches = [None] * len(targets)
    if objects:
        iou = np.array([[overlap(obj['bbox'], bbox) if obj['label'] == label else 0.
                         for obj in objects] for label, *bbox in targets])
        indices, columns = linear_sum_assignment(iou, maximize=True)
        for index, column in zip(indices, columns):
            if iou[index, column] >= .4:
                matches[index] = objects[column]
    return matches


def stability(track):
    positions = np.array([p['position'] for _, p in track])
    sizes = np.array([p['size'] for _, p in track])
    rotations = Rotation.from_matrix([p['rotation'] for _, p in track])
    consecutive = np.diff([i for i, _ in track]) == 1
    delta = (rotations[:-1].inv() * rotations[1:])[consecutive] if len(track) > 1 else None
    result = dict(count=len(track), pairs=int(consecutive.sum()),
                  position_sd_mm=positions.std(0)*1000, size_sd_mm=sizes.std(0)*1000)
    if consecutive.any():
        result['rotation_p95_deg'] = np.percentile(np.degrees(delta.magnitude()), 95)
        label = track[0][1]['label']
        if label in ('bottle', 'can'):
            axis = np.median(sizes, axis=0).argmax()
            cosine = np.abs(delta.as_matrix()[:, axis, axis])
            result['axis'] = 'xyz'[axis]
            result['tilt_p95_deg'] = np.percentile(np.degrees(np.arccos(cosine.clip(0, 1))), 95)
        if label == 'box':
            # Count changes of the closest unsigned axis permutation.
            result['axis_swaps'] = sum(
                np.any(linear_sum_assignment(abs(r), maximize=True)[1] != np.arange(3))
                for r in delta.as_matrix())
    return result


def summary(rows, backend, targets):
    frames = [r[backend] for r in rows]
    matched = [associate(frame['objects'], targets) for frame in frames]
    n = len(frames)
    complete = sum(all(frame) for frame in matched)
    total = [frame['total_ms'] for frame in frames]
    print(backend, n, 'complete', complete, 'complete/s', round(1000*complete/sum(total), 3),
          'extra', sum(len(f['objects'])-sum(x is not None for x in m)
                       for f, m in zip(frames, matched)))
    print('total ms mean, p50, p95', np.round([np.mean(total), *np.percentile(total, [50, 95])], 3))
    print('ROS ms mean', round(np.mean([f['ros_ms'] for f in frames]), 3))
    for target, detections in zip(targets, zip(*matched)):
        tracks = defaultdict(list)
        ids = []
        for index, obj in enumerate(detections):
            if obj is not None:
                ids.append(obj['id'])
                tracks[obj['id']].append((index, obj))
        print(target, 'misses', n-len(ids), 'ID changes', int(np.count_nonzero(np.diff(ids))))
        for ident, track in tracks.items():
            print('ID', ident, stability(track))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('file', type=Path)
    parser.add_argument('--target', nargs=5, action='append', required=True,
                        metavar=('LABEL', 'X1', 'Y1', 'X2', 'Y2'))
    parser.add_argument('--limit', type=int)
    args = parser.parse_args()
    targets = [(label, *map(float, box)) for label, *box in args.target]
    rows = [json.loads(line) for line in args.file.read_text().splitlines()][:args.limit]
    np.set_printoptions(precision=3)
    for key in ('model_ms', 'refine_ms', 'segment_ms', 'preprocess_ms', 'inference_ms'):
        if key in rows[0]:
            print(key, round(np.mean([row[key] for row in rows]), 3))
    for key in ('yopo', 'depth', 'f2g'):
        if key in rows[0]:
            summary(rows, key, targets)


if __name__ == '__main__':
    main()

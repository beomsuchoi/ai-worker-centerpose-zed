#!/usr/bin/env python3
"""기존 /centerpose/detections 와 depth 보정 /centerpose/detections_depth 를 같은 프레임끼리 비교.

사용: python3 compare_depth.py <초> [--gt x,y,z]
출력: 검출률, k(=보정/기존 거리비) 통계, 두 방식의 위치 평균/표준편차, 보정 크기(cm)
"""
import argparse
import time

import numpy as np
import rclpy
from rclpy.node import Node
from vision_msgs.msg import Detection3DArray


def best(msg):
    if not msg.detections:
        return None
    d = max(msg.detections, key=lambda d: d.results[0].hypothesis.score if d.results else 0)
    p, s = d.bbox.center.position, d.bbox.size
    return np.array([p.x, p.y, p.z]), np.array([s.x, s.y, s.z])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('seconds', type=float)
    ap.add_argument('--gt', default='')
    a = ap.parse_args()
    rclpy.init()
    n = Node('compare_depth')
    raw, dep, nframes = {}, {}, [0]

    def on_raw(m):
        nframes[0] += 1
        b = best(m)
        if b:
            raw[(m.header.stamp.sec, m.header.stamp.nanosec)] = b

    def on_dep(m):
        b = best(m)
        if b:
            dep[(m.header.stamp.sec, m.header.stamp.nanosec)] = b

    n.create_subscription(Detection3DArray, '/centerpose/detections', on_raw, 50)
    n.create_subscription(Detection3DArray, '/centerpose/detections_depth', on_dep, 50)
    t0 = time.time()
    while time.time() - t0 < a.seconds:
        rclpy.spin_once(n, timeout_sec=0.05)
    keys = sorted(set(raw) & set(dep))
    print(f'프레임 {nframes[0]} / 검출 {len(raw)} / depth 보정 성공 {len(dep)} / 짝 {len(keys)}')
    if not keys:
        return
    P0 = np.array([raw[k][0] for k in keys])
    P1 = np.array([dep[k][0] for k in keys])
    S1 = np.array([dep[k][1] for k in keys])
    kk = np.linalg.norm(P1, axis=1) / np.linalg.norm(P0, axis=1)
    f = lambda v: '(' + ', '.join(f'{x:+.3f}' for x in v) + ')'  # noqa: E731
    print(f'k = 보정/기존 : median={np.median(kk):.4f}  std={np.std(kk) / np.median(kk) * 100:.2f}%')
    for name, P in (('기존 (CenterPose 단독)', P0), ('depth 보정', P1)):
        print(f'{name:22s} pos(m) mean={f(P.mean(0))} std(mm)=({", ".join(f"{x * 1000:.1f}" for x in P.std(0))})'
              f' dist={np.linalg.norm(P.mean(0)):.3f}m')
        if a.gt:
            g = np.array([float(x) for x in a.gt.split(',')])
            e = P.mean(0) - g
            print(f'{"":22s} GT 오차(mm)=({", ".join(f"{x * 1000:+.0f}" for x in e)}) |e|={np.linalg.norm(e) * 1000:.0f}')
    print(f'depth 보정 크기(cm) median=({", ".join(f"{x * 100:.1f}" for x in np.median(S1, 0))})')
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""토픽별 프레임 간격 분포 (끊김 분석용). raw 구독이라 역직렬화 부하가 없다.
사용: python3 gap_stats.py 15 /centerpose/detections /centerpose/image_visualized/compressed ..."""
import sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rosidl_runtime_py.utilities import get_message
rclpy.init(); n = Node('gap_stats')
dur = float(sys.argv[1]); topics = sys.argv[2:]
time.sleep(1.0)
types = dict(n.get_topic_names_and_types())
rx, st = {t: [] for t in topics}, {}
for t in topics:
    ty = get_message(types[t][0])
    n.create_subscription(ty, t, lambda m, t=t: rx[t].append(time.monotonic()), 50, raw=True)
t0 = time.monotonic()
while time.monotonic() - t0 < dur:
    rclpy.spin_once(n, timeout_sec=0.01)
for t, ts in rx.items():
    if len(ts) < 3:
        print(f'{t}: {len(ts)} msgs'); continue
    d = np.diff(ts) * 1000
    print(f'{t}: {len(ts)/dur:.1f}Hz  gap ms: median={np.median(d):.0f} p95={np.percentile(d,95):.0f} '
          f'max={d.max():.0f}  >100ms:{(d>100).sum()}회')

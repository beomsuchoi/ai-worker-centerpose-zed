#!/usr/bin/env python3
"""CenterPose 검출 결과 통계 (정확도 확인용).

- /centerpose/detections 의 위치/크기/score 를 N 프레임 윈도우로 집계해서
  평균, 표준편차(지터) 를 출력한다. 물체를 고정해 두고 보면 반복정밀도를 알 수 있다.
- ZED depth 가 켜져 있으면(depth_mode != NONE) 검출 중심을 이미지에 투영한 위치의
  depth 와 CenterPose 가 추정한 거리(z)를 비교한다. (CenterPose 는 단안 추정이라
  스케일/거리 오차가 주된 오차원이다)
- 위치/크기는 cuboid_scaling_factor 에 정비례한다 (obj_scale 은 높이=1 로 정규화된 상대값).
  depth 가 켜져 있으면 depth 기준 추천 cuboid_scaling_factor 를 출력한다 (--scale 에 현재값).
- --gt x,y,z 를 주면(카메라 광학 좌표계, m) 실측 위치와의 오차도 출력한다.
- --csv 경로를 주면 프레임별 결과를 저장한다.

사용:
  python3 centerpose_stats.py [--window 30] [--gt 0.0,0.05,0.60] [--csv /tmp/run.csv]
"""
import argparse
import csv
import time
from collections import deque

import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from vision_msgs.msg import Detection3DArray


class CenterPoseStats(Node):

    def __init__(self, a):
        super().__init__('centerpose_stats')
        self.a = a
        self.buf = deque(maxlen=a.window)
        self.K = None
        self.depth = None
        self.depth_stamp = None
        self.frames = 0
        self.hits = 0
        self.last_print = time.time()
        self.gt = np.array([float(v) for v in a.gt.split(',')]) if a.gt else None
        self.csv = None
        if a.csv:
            self.csv_f = open(a.csv, 'w', newline='')
            self.csv = csv.writer(self.csv_f)
            self.csv.writerow(['stamp', 'score', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw',
                               'sx', 'sy', 'sz', 'depth_at_center'])
        cam = a.camera_name
        self.create_subscription(Detection3DArray, a.detections, self.on_det, 10)
        self.create_subscription(
            CameraInfo, f'/{cam}/zed_node/rgb/color/rect/camera_info', self.on_info, 10)
        self.create_subscription(
            Image, f'/{cam}/zed_node/depth/depth_registered', self.on_depth,
            qos_profile_sensor_data)
        self.get_logger().info(f'listening {a.detections} (window={a.window})')

    def on_info(self, msg):
        self.K = np.array(msg.k).reshape(3, 3)
        self.info_wh = (msg.width, msg.height)

    def on_depth(self, msg):
        if msg.encoding != '32FC1':
            return
        self.depth = np.frombuffer(msg.data, dtype=np.float32).reshape(msg.height, msg.width)

    def depth_at(self, p):
        if self.depth is None or self.K is None or p[2] <= 0:
            return float('nan')
        uv = self.K @ p
        u, v = uv[0] / uv[2], uv[1] / uv[2]
        h, w = self.depth.shape
        # depth 해상도가 camera_info 와 다르면 스케일
        u *= w / self.info_wh[0]
        v *= h / self.info_wh[1]
        r = 3
        iu, iv = int(round(u)), int(round(v))
        if not (r <= iu < w - r and r <= iv < h - r):
            return float('nan')
        patch = self.depth[iv - r:iv + r + 1, iu - r:iu + r + 1]
        patch = patch[np.isfinite(patch) & (patch > 0)]
        return float(np.median(patch)) if patch.size else float('nan')

    def on_det(self, msg):
        self.frames += 1
        if not msg.detections:
            self.maybe_print()
            return
        d = max(msg.detections, key=lambda d: d.results[0].hypothesis.score if d.results else 0)
        score = d.results[0].hypothesis.score if d.results else float('nan')
        p = d.bbox.center.position
        q = d.bbox.center.orientation
        s = d.bbox.size
        pos = np.array([p.x, p.y, p.z])
        dz = self.depth_at(pos)
        self.hits += 1
        self.buf.append((pos, np.array([s.x, s.y, s.z]), score, dz))
        if self.csv:
            st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.csv.writerow([f'{st:.6f}', score, p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                               s.x, s.y, s.z, dz])
        self.maybe_print()

    def maybe_print(self):
        if time.time() - self.last_print < self.a.period or not self.buf:
            return
        self.last_print = time.time()
        P = np.array([b[0] for b in self.buf])
        S = np.array([b[1] for b in self.buf])
        sc = np.array([b[2] for b in self.buf])
        dz = np.array([b[3] for b in self.buf])
        m, sd = P.mean(0), P.std(0)
        line = (f'[n={len(P):3d} det={self.hits}/{self.frames}] '
                f'pos(m)=({m[0]:+.3f},{m[1]:+.3f},{m[2]:+.3f}) '
                f'std(mm)=({sd[0]*1e3:.1f},{sd[1]*1e3:.1f},{sd[2]*1e3:.1f}) '
                f'dist={np.linalg.norm(m):.3f} size(m)=({S.mean(0)[0]:.3f},'
                f'{S.mean(0)[1]:.3f},{S.mean(0)[2]:.3f}) score={sc.mean():.2f}')
        if np.isfinite(dz).any():
            dzm = np.nanmean(dz)
            line += f' | zed_depth@center={dzm:.3f} (cp_z - depth={(m[2]-dzm)*1e3:+.0f}mm)'
            # 위치는 cuboid_scaling_factor 에 정비례 -> depth 기준 추천값
            # (depth 는 물체 표면이라 중심보다 약간 가까움: 대략적인 값)
            if m[2] > 0:
                line += f' 추천 cuboid_scaling_factor≈{self.a.scale * dzm / m[2]:.3f}'
        if self.gt is not None:
            err = m - self.gt
            line += f' | GT err(mm)=({err[0]*1e3:+.0f},{err[1]*1e3:+.0f},{err[2]*1e3:+.0f})' \
                    f' |e|={np.linalg.norm(err)*1e3:.0f}'
        self.get_logger().info(line)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--detections', default='/centerpose/detections')
    ap.add_argument('--camera_name', default='zed')
    ap.add_argument('--window', type=int, default=30)
    ap.add_argument('--period', type=float, default=1.0)
    ap.add_argument('--gt', default='', help='x,y,z 실측 위치 (카메라 광학 좌표계, m)')
    ap.add_argument('--csv', default='')
    ap.add_argument('--scale', type=float, default=1.0,
                    help='launch 에 준 cuboid_scaling_factor (추천값 계산용)')
    a, _ = ap.parse_known_args()
    rclpy.init()
    n = CenterPoseStats(a)
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if n.csv:
            n.csv_f.close()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

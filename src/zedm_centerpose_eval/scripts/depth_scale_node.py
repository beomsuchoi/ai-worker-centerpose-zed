#!/usr/bin/env python3
"""CenterPose 거리(스케일)를 ZED depth 로 보정한다.  회전은 CenterPose, 거리는 depth.

원리
----
CenterPose(단안)는 obj_scale(상대 크기) x cuboid_scaling_factor 로 박스를 만들고 PnP 를 푼다.
박스 크기를 k 배 하면 같은 영상에 맞는 해는 위치만 k 배(회전 동일)이고, 이때 박스 표면의
각 점은 '자기 픽셀의 시선 방향을 따라' 정확히 k 배 멀어진다.
그래서 CenterPose pose 로 박스를 depth 이미지에 렌더링한 예측 표면 거리 d_pred 와
ZED 실측 d_zed 를 같은 픽셀에서 비교하면 픽셀마다 d_zed / d_pred = k 가 된다.
(표면 vs 중심 편향이 없다: 표면은 표면끼리 비교)
  -> k = median(d_zed / d_pred)   (가림/배경 이상치 제거 후)
  -> position' = k * position, size' = k * size, orientation 그대로

모드
----
  frame : 매 프레임 k 추정 (거리는 사실상 depth 가 결정)          [기본]
  calib : 처음 calib_frames 개의 유효 프레임으로 k 를 추정해 고정 (물체 크기를 자동으로 재는 것)
          ~/recalibrate (std_srvs/Trigger) 로 다시 측정

입력 : /centerpose/detections, <zed>/depth/depth_registered (32FC1), <zed>/rgb/color/rect/camera_info
출력 : /centerpose/detections_depth  (Detection3DArray, 미터 단위 보정 결과)
"""
import copy
import time
from collections import OrderedDict, deque

import cv2
import numpy as np
import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from vision_msgs.msg import Detection3DArray


# ----------------------------------------------------------------------------- core
def cuboid_corners(R, t, size):
    """시각화/디코더와 같은 꼭짓점 (cuboid3d.cpp GenerateVertices) -> camera frame (8,3)."""
    w, h, d = size
    sx, sy, sz = np.meshgrid([-w / 2, w / 2], [-h / 2, h / 2], [-d / 2, d / 2], indexing='ij')
    V = np.stack([sx.ravel(), sy.ravel(), sz.ravel()], 1)
    return V @ R.T + t


def render_cuboid_depth(R, t, size, K, us, vs):
    """픽셀 (us, vs) 시선이 박스(OBB)와 처음 만나는 점의 z(depth). 안 만나면 nan.

    광선: X(s) = s * [ (u-cx)/fx, (v-cy)/fy, 1 ]  -> z = s  (s 가 바로 depth)
    """
    rays = np.stack([(us - K[0, 2]) / K[0, 0], (vs - K[1, 2]) / K[1, 1], np.ones_like(us)], 1)
    o = -R.T @ t                      # 카메라 원점을 물체 좌표계로
    dvec = rays @ R                   # = (R^T ray)^T
    half = np.asarray(size) / 2.0
    with np.errstate(divide='ignore', invalid='ignore'):
        inv = 1.0 / dvec
        t1 = (-half - o) * inv
        t2 = (half - o) * inv
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    hit = (tmax >= tmin) & (tmin > 0)
    return np.where(hit, tmin, np.nan)


def estimate_scale(R, t, size, K, depth, stride=4, inlier_tol=0.10, min_pixels=40,
                   estimator='inside', margin=0.05, quantile=0.10):
    """반환: (k or None, info dict).
    estimator='inside' : depth 3D 점이 k 배 박스 안에 가장 많이 드는 k (배경/가림에 강함, 기본)
    estimator='median' : median(d_zed / d_pred) (박스 안이 물체로 꽉 찬 경우에만 정확)
    """
    H, W = depth.shape
    P = cuboid_corners(R, t, size)
    if np.any(P[:, 2] <= 1e-4):
        return None, {'reason': 'behind_camera'}
    uv = (P @ K.T)
    uv = uv[:, :2] / uv[:, 2:3]
    hull = cv2.convexHull(uv.astype(np.float32))
    x0, y0, bw, bh = cv2.boundingRect(hull)
    x0, y0 = max(x0, 0), max(y0, 0)
    x1, y1 = min(x0 + bw, W), min(y0 + bh, H)
    if x1 - x0 < 4 or y1 - y0 < 4:
        return None, {'reason': 'outside_image'}
    us, vs = np.meshgrid(np.arange(x0, x1, stride, dtype=np.float64),
                         np.arange(y0, y1, stride, dtype=np.float64))
    us, vs = us.ravel(), vs.ravel()
    d_pred = render_cuboid_depth(R, t, size, K, us, vs)
    d_zed = depth[vs.astype(int), us.astype(int)].astype(np.float64)
    ok = np.isfinite(d_pred) & np.isfinite(d_zed) & (d_zed > 0)
    n_box = int(np.isfinite(d_pred).sum())
    if ok.sum() < min_pixels:
        return None, {'reason': 'few_depth_pixels', 'n_box': n_box, 'n_valid': int(ok.sum())}
    ratio = d_zed[ok] / d_pred[ok]
    if estimator == 'inside':
        # k 후보마다 depth 3D 점이 'k 배 한 박스' 안에 드는 픽셀 수를 세서 최대인 k 를 고른다.
        # 박스 뒤 바닥/배경(비율 큼)은 박스 밖이라 자동으로 빠지고, 박스 앞 가림(손, 바지)도 빠진다.
        rays = np.stack([(us[ok] - K[0, 2]) / K[0, 0], (vs[ok] - K[1, 2]) / K[1, 1],
                         np.ones(ok.sum())], 1) * d_zed[ok][:, None]       # 실측 3D 점
        obj0 = (rays @ R)                                                 # R^T P
        Rt = R.T @ t
        half = np.asarray(size) / 2.0 * (1.0 + margin)
        ks = np.median(ratio) * np.exp(np.linspace(np.log(0.5), np.log(2.0), 121))
        cnt = np.array([(np.abs(obj0 / k - Rt) <= half).all(1).sum() for k in ks])
        if cnt.max() < min_pixels:
            return None, {'reason': 'few_inside', 'n_box': n_box, 'n_valid': int(ok.sum())}
        # 1) 물체 픽셀 선택: 박스 안에 드는 수가 최대인 구간의 k 들 중 하나라도에서 박스 안인 픽셀
        top = np.where(cnt >= 0.95 * cnt.max())[0]
        sel = np.zeros(ok.sum(), bool)
        for i in top:
            sel |= (np.abs(obj0 / ks[i] - Rt) <= half).all(1)
        # 2) 물체 표면은 박스 면 '안쪽(뒤)' 에 있으므로 박스 면에 닿는 앞쪽 표면 = 낮은 분위수
        k = float(np.percentile(ratio[sel], quantile * 100))
        return k, {'n_box': n_box, 'n_valid': int(ok.sum()), 'n_inlier': int(sel.sum()),
                   'inlier_ratio': float(sel.mean()), 'k_spread': 0.0}
    k0 = np.median(ratio)
    inl = np.abs(ratio / k0 - 1.0) < inlier_tol      # 가림(손)/배경(박스 밖 바닥) 제거
    if inl.sum() < min_pixels:
        return None, {'reason': 'few_inliers', 'n_box': n_box, 'n_valid': int(ok.sum())}
    k = float(np.median(ratio[inl]))
    return k, {'n_box': n_box, 'n_valid': int(ok.sum()), 'n_inlier': int(inl.sum()),
               'inlier_ratio': float(inl.mean()), 'k_spread': float(np.std(ratio[inl]) / k)}


def scale_detections(msg, ks):
    out = Detection3DArray()
    out.header = msg.header
    for d, k in zip(msg.detections, ks):
        if k is None:
            continue
        d2 = copy.deepcopy(d)          # 원본(로그/다른 구독자용)은 건드리지 않음
        for v in (d2.bbox.center.position, d2.bbox.size):
            v.x, v.y, v.z = v.x * k, v.y * k, v.z * k
        for r in d2.results:
            p = r.pose.pose.position
            p.x, p.y, p.z = p.x * k, p.y * k, p.z * k
        out.detections.append(d2)
    return out


# ----------------------------------------------------------------------------- node
def skey(h):
    return h.stamp.sec * 1_000_000_000 + h.stamp.nanosec


class DepthScaleNode(Node):

    def __init__(self):
        super().__init__('depth_scale')
        cam = self.declare_parameter('camera_name', 'zed').value
        self.mode = self.declare_parameter('mode', 'frame').value          # frame | calib
        self.calib_frames = int(self.declare_parameter('calib_frames', 60).value)
        self.stride = int(self.declare_parameter('stride', 4).value)
        self.tol = float(self.declare_parameter('inlier_tol', 0.10).value)
        self.alpha = float(self.declare_parameter('smoothing', 0.0).value)  # frame 모드 EMA (0=끔)
        self.estimator = self.declare_parameter('estimator', 'inside').value   # inside | median
        self.quantile = float(self.declare_parameter('quantile', 0.10).value)
        self.K = None
        self.depths = OrderedDict()
        self.dets = OrderedDict()
        self.k_fixed = None
        self.calib_buf = []
        self.k_ema = None
        self.log = deque(maxlen=60)
        self.last_print = time.time()

        self.pub = self.create_publisher(Detection3DArray, '/centerpose/detections_depth', 10)
        info_topic = self.declare_parameter('camera_info_topic', '').value or \
            f'/{cam}/zed_node/rgb/color/rect/camera_info'
        depth_topic = self.declare_parameter('depth_topic', '').value or \
            f'/{cam}/zed_node/depth/depth_registered'
        self.create_subscription(CameraInfo, info_topic, self.on_info, 5)
        self.create_subscription(Image, depth_topic, self.on_depth, qos_profile_sensor_data)
        self.create_subscription(Detection3DArray, '/centerpose/detections', self.on_det, 10)
        self.create_service(Trigger, '~/recalibrate', self.on_recalib)
        self.get_logger().info(f'mode={self.mode} estimator={self.estimator} stride={self.stride} '
                               f'depth={depth_topic} info={info_topic}')

    # --- callbacks
    def on_info(self, m):
        self.K = np.array(m.k, dtype=np.float64).reshape(3, 3)
        self.info_wh = (m.width, m.height)

    def on_depth(self, m):
        if m.encoding != '32FC1':
            self.get_logger().warn(f'depth encoding {m.encoding} 미지원', throttle_duration_sec=5)
            return
        self.depths[skey(m.header)] = np.frombuffer(m.data, np.float32).reshape(m.height, m.width)
        while len(self.depths) > 10:
            self.depths.popitem(last=False)
        self.match()

    def on_det(self, m):
        self.dets[skey(m.header)] = m
        while len(self.dets) > 10:
            self.dets.popitem(last=False)
        self.match()

    def on_recalib(self, req, res):
        self.k_fixed, self.calib_buf = None, []
        res.success, res.message = True, f'recalibrating ({self.calib_frames} frames)'
        return res

    # --- processing
    def match(self):
        for k in list(self.dets.keys()):
            if k in self.depths:
                self.process(self.dets.pop(k), self.depths[k])

    def process(self, msg, depth):
        if self.K is None:
            return
        K = self.K.copy()
        if depth.shape[1] != self.info_wh[0]:          # depth 해상도가 다르면 K 스케일
            s = depth.shape[1] / self.info_wh[0]
            K[:2] *= s
        ks, infos = [], []
        for d in msg.detections:
            p, q, sz = d.bbox.center.position, d.bbox.center.orientation, d.bbox.size
            R = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
            k, info = estimate_scale(R, np.array([p.x, p.y, p.z]), (sz.x, sz.y, sz.z), K, depth,
                                     self.stride, self.tol, estimator=self.estimator,
                                     quantile=self.quantile)
            ks.append(k)
            infos.append((k, info, d))

        if self.mode == 'calib':
            best = [k for k in ks if k is not None]
            if self.k_fixed is None:
                if best:
                    self.calib_buf.append(best[0])
                if len(self.calib_buf) >= self.calib_frames:
                    self.k_fixed = float(np.median(self.calib_buf))
                    self.get_logger().info(
                        f'calibration done: k={self.k_fixed:.4f} '
                        f'(spread {np.std(self.calib_buf) / self.k_fixed * 100:.1f}%)')
                ks = [None] * len(ks)                   # 캘리브레이션 중에는 출력 안 함
            else:
                ks = [self.k_fixed] * len(ks)
        elif self.alpha > 0 and ks and ks[0] is not None:
            self.k_ema = ks[0] if self.k_ema is None else \
                self.alpha * self.k_ema + (1 - self.alpha) * ks[0]
            ks[0] = self.k_ema

        self.pub.publish(scale_detections(msg, ks))
        for (k_raw, info, d), k_used in zip(infos, ks):
            self.log.append((k_raw, k_used, info, d))
        self.report()

    def report(self):
        if time.time() - self.last_print < 1.0 or not self.log:
            return
        self.last_print = time.time()
        k_raw = [x[0] for x in self.log if x[0] is not None]
        last = self.log[-1]
        if not k_raw:
            self.get_logger().info(f'k 추정 실패: {last[2]}')
            return
        k_used = last[1]
        d = last[3]
        s = d.bbox.size
        p = d.bbox.center.position
        kk = k_used if k_used is not None else np.median(k_raw)
        state = ('calib %d/%d' % (len(self.calib_buf), self.calib_frames)
                 if self.mode == 'calib' and self.k_fixed is None else self.mode)
        self.get_logger().info(
            f'[{state}] k(frame) median={np.median(k_raw):.4f} std={np.std(k_raw) / np.median(k_raw) * 100:.1f}% '
            f'| k used={kk:.4f} | dist={np.linalg.norm([p.x, p.y, p.z]) * kk:.3f}m '
            f'size(cm)=({s.x * kk * 100:.1f}, {s.y * kk * 100:.1f}, {s.z * kk * 100:.1f}) '
            f'| px valid/box={last[2].get("n_valid", 0)}/{last[2].get("n_box", 0)} '
            f'inlier={last[2].get("inlier_ratio", 0) * 100:.0f}%')


def main():
    rclpy.init()
    n = DepthScaleNode()
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

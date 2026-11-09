#!/usr/bin/env python3
"""depth_scale_node 핵심 계산 검증 (합성 데이터, 정답 k 를 알고 있음).

장면: ZED M HD720 내부 파라미터, 신발 크기 박스(10x11x28cm)가 0.6m 앞 바닥에 놓임.
CenterPose 출력은 '스케일만 틀린' pose (위치, 크기 x c) 로 만든다 -> 정답 k = 1/c.
실행: python3 test_depth_scale.py
"""
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'scripts'))
from depth_scale_node import estimate_scale, render_cuboid_depth  # noqa: E402

W, H = 1280, 720
K = np.array([[700.0, 0, 640.0], [0, 700.0, 360.0], [0, 0, 1]])
rng = np.random.default_rng(0)

R_true = Rotation.from_euler('xyz', [-110, 15, 30], degrees=True).as_matrix()
t_true = np.array([0.04, 0.03, 0.60])
size_true = np.array([0.10, 0.11, 0.28])


def make_depth(noise=0.0, occluder=False, background=0.75, fill=1.0, floor=False):
    """fill<1: 실제 물체가 박스보다 작음(신발처럼 박스를 꽉 채우지 않음, 바닥면은 공유).
    floor: 물체 아래 바닥 평면을 렌더링 (박스 영역 안에서 물체 뒤로 바닥이 보임)."""
    us, vs = np.meshgrid(np.arange(W, dtype=float), np.arange(H, dtype=float))
    us, vs = us.ravel(), vs.ravel()
    inner = size_true * np.array([fill, fill, 1.0])
    t_in = t_true + R_true @ np.array([0, -(size_true[1] - inner[1]) / 2, 0])  # 바닥면 맞춤
    d = render_cuboid_depth(R_true, t_in, inner, K, us, vs)
    if floor:
        t_fl = t_true + R_true @ np.array([0, -size_true[1] / 2 - 0.0005, 0])
        dfl = render_cuboid_depth(R_true, t_fl, (5.0, 0.001, 5.0), K, us, vs)
        d = np.fmin(d, dfl)
    d = d.reshape(H, W)
    d = np.where(np.isfinite(d), d, background)            # 박스 뒤 배경
    d = d * (1 + noise * rng.standard_normal(d.shape))
    if occluder:                                           # 박스 일부를 가리는 손 (0.40m)
        uv = K @ t_true
        u, v = int(uv[0] / uv[2]), int(uv[1] / uv[2])
        d[v - 10:v + 60, u - 60:u + 10] = 0.40
    d[rng.random(d.shape) < 0.05] = np.nan                 # depth 구멍 5%
    return d.astype(np.float32)


def run(name, c, depth, rot_err_deg=0.0, expect_tol=0.01, estimator='inside'):
    R_cp = Rotation.from_euler('y', rot_err_deg, degrees=True).as_matrix() @ R_true
    k, info = estimate_scale(R_cp, t_true * c, size_true * c, K, depth, estimator=estimator)
    name = f'[{estimator:6s}] {name}'
    k_true = 1.0 / c
    err = (k / k_true - 1) * 100 if k else float('nan')
    dist_err_mm = (np.linalg.norm(t_true * c * k) - np.linalg.norm(t_true)) * 1000 if k else float('nan')
    ok = k is not None and abs(err) < expect_tol * 100
    print(f'[{"PASS" if ok else "FAIL"}] {name:50s} k_true={k_true:7.4f} k={k if k else 0:7.4f} '
          f'err={err:+.2f}% dist_err={dist_err_mm:+.1f}mm inlier={info.get("inlier_ratio", 0) * 100:.0f}%')
    return ok


results = [
    run('깨끗한 depth, scale 1.0 (높이 1m 가정)', 1 / 0.11, make_depth(), expect_tol=0.02),
    run('깨끗한 depth, 높이를 0.21로 잘못 입력', 0.21 / 0.11, make_depth(), expect_tol=0.02),
    run('depth 노이즈 1%', 1 / 0.11, make_depth(noise=0.01), expect_tol=0.02),
    run('노이즈 1% + 손으로 일부 가림', 1 / 0.11, make_depth(noise=0.01, occluder=True), expect_tol=0.02),
    run('노이즈 1% + 회전 오차 5도', 1 / 0.11, make_depth(noise=0.01), rot_err_deg=5, expect_tol=0.03),
    run('노이즈 1% + 회전 오차 15도', 1 / 0.11, make_depth(noise=0.01), rot_err_deg=15, expect_tol=0.10),
    # 신발처럼 물체가 박스를 꽉 채우지 않고(80%) 뒤에 바닥이 보이는 경우
    run('물체 80% + 바닥 + 노이즈 1%', 1 / 0.11, make_depth(noise=0.01, fill=0.8, floor=True),
        expect_tol=0.05),
    run('물체 80% + 바닥 + 가림 + 회전 5도', 1 / 0.11,
        make_depth(noise=0.01, fill=0.8, floor=True, occluder=True), rot_err_deg=5, expect_tol=0.05),
]
print('\n-- 비교: median 방식 (박스가 꽉 찬 경우에만 정확) --')
run('깨끗한 depth', 1 / 0.11, make_depth(), estimator='median')
run('물체 80% + 바닥 + 노이즈 1%', 1 / 0.11, make_depth(noise=0.01, fill=0.8, floor=True),
    expect_tol=0.05, estimator='median')

# 비교: 중심 한 점 depth 방식 (centerpose_stats.py 추천값) 의 표면 편향
d = make_depth()
uv = K @ t_true
center_depth = d[int(uv[1] / uv[2]), int(uv[0] / uv[2])]
print(f'\n[참고] 중심 한 점 방식: depth@center={center_depth:.4f}m vs 실제 중심 z={t_true[2]:.4f}m '
      f'-> k 편향 {(center_depth / t_true[2] - 1) * 100:+.1f}%  (표면 비율 방식은 이 편향이 없음)')
sys.exit(0 if all(results) else 1)

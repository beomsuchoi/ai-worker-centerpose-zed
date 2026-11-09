import sys, numpy as np
sys.path.insert(0, '/workspaces/isaac_ros-dev/src/zedm_centerpose_eval/test')
sys.argv = ['x']
import importlib.util
spec = importlib.util.spec_from_file_location('t', '/workspaces/isaac_ros-dev/src/zedm_centerpose_eval/test/test_depth_scale.py')
src = open(spec.origin).read().split('results = [')[0]
g = {'__file__': spec.origin}; exec(src, g)
from scipy.spatial.transform import Rotation
est = g['estimate_scale']; R0, t0, s0, K = g['R_true'], g['t_true'], g['size_true'], g['K']
sc = {'꽉참 깨끗': g['make_depth'](), '꽉참 노이즈1%': g['make_depth'](noise=0.01),
      '꽉참 노이즈+가림': g['make_depth'](noise=0.01, occluder=True),
      '80%+바닥 노이즈': g['make_depth'](noise=0.01, fill=0.8, floor=True),
      '60%+바닥 노이즈': g['make_depth'](noise=0.01, fill=0.6, floor=True),
      '80%+바닥+가림': g['make_depth'](noise=0.01, fill=0.8, floor=True, occluder=True)}
c = 1/0.11
print('quantile ' + ' '.join(f'{k:>14s}' for k in sc))
for q in (0.1, 0.15, 0.2, 0.25, 0.3, 0.4, 0.5):
    row = []
    for name, d in sc.items():
        errs = []
        for rot in (0, 5):
            R = Rotation.from_euler('y', rot, degrees=True).as_matrix() @ R0
            k, _ = est(R, t0 * c, s0 * c, K, d, quantile=q)
            errs.append((k * c - 1) * 100 if k else np.nan)
        row.append('/'.join(f'{e:+.1f}' for e in errs))
    print(f'  {q:4.2f}   ' + ' '.join(f'{r:>14s}' for r in row))
print('(각 칸: 회전오차 0도 / 5도 일 때 k 오차 %)')

"""All pose geometry uses the rectified optical frame, object to camera."""
from dataclasses import dataclass
from itertools import product

import numpy as np

# Fixed order, zero-based labels in HouseCat6DDataset.METAINFO.
TARGETS = {0: 'box', 1: 'bottle', 2: 'can'}
SIGNS = np.array(list(product((-0.5, 0.5), repeat=3)))
EDGES = [(i, i ^ bit) for i in range(8) for bit in (1, 2, 4) if not i & bit]


@dataclass
class Pose:
    label: str
    score: float
    rotation: np.ndarray
    position: np.ndarray
    size: np.ndarray
    bbox: np.ndarray
    track_id: int = 0


def rectified_matrix(info, width, height):
    """P is already calibrated for the rectified stream. Scale only to RGB size."""
    if min(info.width, info.height, width, height) <= 0:
        raise ValueError('missing stream dimensions')
    k = np.array(info.p, dtype=np.float64).reshape(3, 4)[:, :3].copy()
    if not k.any():
        k = np.array(info.k, dtype=np.float64).reshape(3, 3)
    if (not np.isfinite(k).all() or min(k[0, 0], k[1, 1]) <= 0
            or not np.allclose(k[2], [0., 0., 1.])):
        raise ValueError('uncalibrated camera')
    k[0] *= width / info.width
    k[1] *= height / info.height
    return k


def project(points, k):
    uvz = np.asarray(points) @ k.T
    if not np.isfinite(uvz).all() or np.any(uvz[..., 2] <= 1e-5):
        raise ValueError('point outside camera frustum')
    return uvz[..., :2] / uvz[..., 2:3]


def corners(pose):
    return (SIGNS * pose.size) @ pose.rotation.T + pose.position


def decode(labels, scores, transforms, sizes, boxes, threshold):
    """Keep every valid target instance. Never apply the evaluator's size scaling."""
    poses = []
    for idx, score, transform, size, box in zip(labels, scores, transforms, sizes, boxes):
        if int(idx) not in TARGETS or not threshold <= score <= 1.0:
            continue
        r, t = transform[:3, :3], transform[:3, 3]
        if (not np.isfinite(transform).all() or not np.isfinite(size).all()
                or not np.isfinite(box).all() or np.any(size <= 0) or t[2] <= 0
                or not np.allclose(r.T @ r, np.eye(3), atol=0.005)
                or not np.isclose(np.linalg.det(r), 1., atol=0.005)
                or not np.allclose(transform[3], [0, 0, 0, 1])):
            continue
        poses.append(Pose(TARGETS[int(idx)], float(score), r, t, size, box))
    return sorted(poses, key=lambda pose: pose.bbox[0])

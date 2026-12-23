"""Shared full-frame work for F2G-Pose's fixed 224-pixel affine crop."""
from functools import lru_cache

import cv2
import numpy as np
from scipy.spatial import KDTree

from f2g_pose.crop import aug_bbox_eval, crop_resize_by_warp_affine, get_2d_coord_np, get_bbox
from f2g_pose.preprocess import Observation, intrinsics_matrix, sample_indices


@lru_cache(maxsize=1)
def pixel_grid(width, height):
    return np.ascontiguousarray(get_2d_coord_np(width, height, fmt='HWC'))


class Frame:
    """Match the pinned F2G evaluation preprocessing for aligned binary YOLO masks."""
    def __init__(self, rgb, depth, k, depth_scale, size, seed):
        self.rgb = rgb
        self.size = (size, size)
        self.seed = seed
        self.factor = size / 224
        self.k = intrinsics_matrix(k).copy()
        self.k[:2] *= self.factor
        if rgb.shape[:2] != depth.shape or depth_scale not in (1., .001):
            raise ValueError('Expected registered metric or millimetre depth')
        z = depth.astype(np.float32, copy=False)
        if depth_scale != 1.:
            z = z * depth_scale
        self.valid = (z > 0) & (z <= 1000)
        self.depth = np.where(self.valid, z, np.float32(0))
        self.grid = pixel_grid(rgb.shape[1], rgb.shape[0])

    def prepare(self, mask, workers=1):
        if mask.shape != self.depth.shape or mask.dtype != np.uint8:
            raise ValueError('Expected a native-resolution YOLO mask')
        x, y, w, h = cv2.boundingRect(mask)
        region = np.s_[y:y+h, x:x+w]
        if np.count_nonzero(self.valid[region] & mask[region]) < 50:
            raise ValueError('Fewer than 50 valid depth pixels inside the target mask.')
        top, bottom, left, right = get_bbox([y, x, y+h-1, x+w-1], *mask.shape)
        center, side = aug_bbox_eval(np.array([left, top, right, bottom]), *mask.shape)

        def crop(image, warp=cv2.INTER_NEAREST, resize=cv2.INTER_NEAREST):
            tile = crop_resize_by_warp_affine(image, center, side, 224, interpolation=warp)
            return cv2.resize(tile, self.size, interpolation=resize)

        z = crop(self.depth)
        rows, cols = np.nonzero((z > 0) & (crop(mask) != 0))
        count = len(rows)
        if count < 50:
            raise ValueError('Fewer than 50 valid depth pixels after the model crop.')

        # Sample before back-projection, using the same order and RNG as F2G.
        rng = np.random.default_rng(self.seed)
        ids = sample_indices(count, 1536, rng)
        rows, cols = rows[ids], cols[ids]
        xy = (crop(self.grid, resize=cv2.INTER_LINEAR)[rows, cols] * self.factor).astype(int)
        z = z[rows, cols]
        x = (xy[:, 0] - self.k[0, 2]) * z / self.k[0, 0]
        y = (xy[:, 1] - self.k[1, 2]) * z / self.k[1, 1]
        points = np.column_stack((x, y, z)).astype(np.float32)
        distances = KDTree(points).query(points, k=51, workers=workers)[0][:, 1:].mean(axis=1)
        keep = np.flatnonzero(distances <= distances.mean() + distances.std())
        if len(keep) < 50:
            raise ValueError('Fewer than 50 points remain after outlier removal.')
        chosen = keep[sample_indices(len(keep), 1024, rng)]
        points = points[chosen]
        origin = np.median(points, axis=0)
        rgb = crop(self.rgb, cv2.INTER_LINEAR, cv2.INTER_CUBIC)
        pixels = rgb.transpose(2, 0, 1).astype(np.float32) / 255
        return Observation(points-origin, pixels, rows[chosen], cols[chosen], origin, count)

"""Object position for top-down picking from the depth image (no ROS dependency).

CenterPose's 3D size/distance (its scale) is unreliable for objects in a tote (walls and floor
in the depth around the object, object cut by the image border): on the robot the estimated
height of a 21 cm object varied 0.18-0.30 m, which moved the grasp by several cm. What a
top-down grasp needs is the object's top height and the xy of its top face, and both can be
measured directly from depth:

1. Project the CenterPose cuboid to the image -> the object's 2D box. The projection does not
   depend on the (unknown) scale, so the raw /centerpose/detections works as well.
2. Back-project the depth pixels in that box to base_link.
3. Keep points above the tote floor and near the object (the cuboid, scaled so that its bottom
   sits on the tote floor, gives the first xy guess).
4. Top = 95th percentile of their height; top-face center = median xy of the points within
   `band` of the top.
"""
import itertools

import numpy as np

from ffw_bin_pick.grasp import quaternion_to_rotation


def cuboid_corners(center, rotation, size):
    half = np.asarray(size, dtype=float) / 2
    return np.array([np.asarray(center, dtype=float) + rotation @ (half * np.array(signs))
                     for signs in itertools.product((-1.0, 1.0), repeat=3)])


def floor_snapped(center_cam, rotation_cam, size, cam_rotation, cam_translation, floor_z):
    """Scale the cuboid about the camera so that its bottom touches the tote floor.

    Returns (center_base, size, scale) or None if the geometry is degenerate.
    """
    center_base = cam_rotation @ np.asarray(center_cam, dtype=float) + cam_translation
    rotation_base = cam_rotation @ rotation_cam
    up = int(np.argmax(np.abs(rotation_base[2, :])))
    height = float(size[up])
    denom = (center_base[2] - cam_translation[2]) - height / 2
    if abs(denom) < 1e-6:
        return None
    scale = (floor_z - cam_translation[2]) / denom
    if not 0.2 < scale < 5.0:
        return None
    return (cam_translation + scale * (center_base - cam_translation),
            np.asarray(size, dtype=float) * scale, scale)


def estimate_top(center_cam, quat_cam, size, K, depth, cam_quat, cam_translation, floor_z,
                 band=0.015, min_points=30, floor_margin=0.015):
    """Measure the object's top and top-face center from depth.

    center_cam / quat_cam / size: CenterPose cuboid in the camera optical frame (any scale)
    K: 3x3 intrinsics matching `depth` (metres, float array, NaN/<=0 = invalid)
    cam_quat, cam_translation: camera pose in base_link
    Returns dict(center, size, top_z, height, points, snapped_center, scale) or None.
    """
    R_cam = quaternion_to_rotation(cam_quat)
    t_cam = np.asarray(cam_translation, dtype=float)
    R_obj = quaternion_to_rotation(quat_cam)
    snapped = floor_snapped(center_cam, R_obj, size, R_cam, t_cam, floor_z)
    if snapped is None:
        return None
    guess, snapped_size, scale = snapped

    corners = cuboid_corners(center_cam, R_obj, size)
    if np.any(corners[:, 2] <= 0.05):
        return None
    uv = (K @ corners.T).T
    uv = uv[:, :2] / uv[:, 2:3]
    h, w = depth.shape[:2]
    u0, v0 = np.floor(uv.min(axis=0)).astype(int)
    u1, v1 = np.ceil(uv.max(axis=0)).astype(int)
    u0, u1 = max(0, u0), min(w - 1, u1)
    v0, v1 = max(0, v0), min(h - 1, v1)
    if u1 <= u0 or v1 <= v0:
        return None

    vs, us = np.mgrid[v0:v1 + 1, u0:u1 + 1]
    z = np.asarray(depth[vs, us], dtype=float)
    ok = np.isfinite(z) & (z > 0.05)
    if not np.any(ok):
        return None
    pts_cam = np.stack([(us[ok] - K[0, 2]) * z[ok] / K[0, 0],
                        (vs[ok] - K[1, 2]) * z[ok] / K[1, 1], z[ok]], axis=1)
    pts = pts_cam @ R_cam.T + t_cam

    rotation_base = R_cam @ R_obj
    up = int(np.argmax(np.abs(rotation_base[2, :])))
    horizontal = [k for k in range(3) if k != up]
    radius = max(0.035, 0.6 * float(max(snapped_size[horizontal])))
    above = pts[pts[:, 2] > floor_z + floor_margin]
    near = above[np.linalg.norm(above[:, :2] - guess[:2], axis=1) < radius]
    if len(near) < min_points:
        return None
    top = float(np.percentile(near[:, 2], 95))
    top_band = near[near[:, 2] > top - band]
    if len(top_band) < min(min_points, 10):
        return None
    xy = np.median(top_band[:, :2], axis=0)
    height = top - floor_z
    size_out = snapped_size * (height / float(snapped_size[up]))
    center = np.array([xy[0], xy[1], floor_z + height / 2])
    return dict(center=center, size=size_out, rotation=rotation_base, top_z=top, height=height,
                points=int(len(top_band)), snapped_center=guess, scale=scale)

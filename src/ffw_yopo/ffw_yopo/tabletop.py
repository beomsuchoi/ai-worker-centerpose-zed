"""Optional RGB-D refinement for upright, supported objects. No ROS or model code."""
from dataclasses import replace

import numpy as np

from .geometry import corners, project


class Rejected(ValueError):
    """No trustworthy geometric constraint for this frame or instance."""


def cloud(depth, k, bounds, step):
    h, w = depth.shape
    x0, y0, x1, y1 = map(int, bounds)
    v, u = np.mgrid[max(0, y0):min(h, y1):step, max(0, x0):min(w, x1):step]
    z = depth[v, u]
    ok = np.isfinite(z) & (z > .12) & (z < 2.)
    x = (u[ok] - k[0, 2]) * z[ok] / k[0, 0]
    y = (v[ok] - k[1, 2]) * z[ok] / k[1, 1]
    return np.column_stack((x, y, z[ok]))


def plane(points, table=False):
    """Return normal facing camera and offset n.p=d, using RANSAC and TLS."""
    if len(points) < 80:
        raise Rejected('few_depth_pixels')
    rng = np.random.default_rng(12)
    if len(points) > 2400:
        points = points[rng.choice(len(points), 2400, replace=False)]
    a, b, c = points[rng.integers(len(points), size=(3, 180))]
    normals = np.cross(b - a, c - a)
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths > 1e-5
    if table:
        valid &= np.abs(normals[:, 1]) > .72 * lengths
    if not valid.any():
        raise Rejected('no_plane')
    normals = normals[valid] / lengths[valid, None]
    offsets = (a[valid] * normals).sum(axis=1)
    hits = np.abs(np.einsum('ij,kj->ik', points, normals) - offsets) < .005
    support = hits.sum(axis=0)
    on = points[hits[:, support.argmax()]]
    if len(on) < max(60, len(points) * (.19 if table else .53)):
        raise Rejected('weak_plane')
    for _ in range(2):
        center = on.mean(axis=0)
        _, sigma, rows = np.linalg.svd(on - center, full_matrices=False)
        if sigma[1] / np.sqrt(len(on)) < (.035 if table else .009):
            raise Rejected('narrow_plane')
        normal = rows[-1]
        if normal @ center > 0.:
            normal = -normal
        offset = normal @ center
        on = points[np.abs(points @ normal - offset) < .006]
        if len(on) < 60:
            raise Rejected('weak_plane')
    if table and (normal[1] > -.72 or offset > -.06):
        raise Rejected('no_table')
    return normal, offset


def support_plane(depth, k):
    h, w = depth.shape
    return plane(cloud(depth, k, (.12*w, .58*h, .88*w, .97*h), max(3, w//160)), True)


def foot_cloud(poses, depth, k):
    """Sample near visible feet, excluding detections and distant foreground/background."""
    height, width = depth.shape
    step = max(2, width // 240)
    image = depth[::step, ::step]
    v, u = np.mgrid[0:height:step, 0:width:step]
    valid = np.isfinite(image) & (image > .12) & (image < 2.)
    region = np.zeros_like(valid)
    for obj in poses:
        x0, y0, x1, y1 = map(float, obj.bbox)
        width_px, height_px = x1-x0, y1-y0
        valid &= ~((u >= x0) & (u <= x1) & (v >= y0) & (v <= y1))
        if (min(width_px, height_px) < 24 or x0 < 0 or y0 < 0
                or x1 >= width or y1 >= height):
            continue
        # Use a surface depth for range gating only, never as the object's centre.
        roi = depth[max(int(y0+.3*height_px),0):int(y0+.7*height_px):3,
                    max(int(x0+.3*width_px),0):int(x0+.7*width_px):3]
        good = roi[np.isfinite(roi) & (roi > .12) & (roi < 2.)]
        if len(good) < 15:
            continue
        z = np.median(good)
        pad = min(width_px, .55 * height_px)
        region |= ((u >= x0-pad) & (u <= x1+pad)
                   & (v >= y1-.19*height_px) & (v <= y1+.22*height_px)
                   & (image > .92*z) & (image < 1.25*z))
    sel = valid & region
    z = image[sel]
    return np.column_stack(((u[sel]-k[0, 2])*z/k[0, 0], (v[sel]-k[1, 2])*z/k[1, 1], z))


def bin_support(poses, depth, k):
    points = foot_cloud(poses, depth, k)
    if len(points) < 100:
        raise Rejected('few_depth_pixels')
    rng = np.random.default_rng(13)
    if len(points) > 1800:
        points = points[rng.choice(len(points), 1800, replace=False)]
    a, b, c = points[rng.integers(len(points), size=(3, 320))]
    n = np.cross(b-a, c-a)
    lengths = np.linalg.norm(n, axis=1)
    valid = (lengths > .0002) & (np.abs(n[:, 1]) > .72*lengths)
    if not valid.any():
        raise Rejected('no_plane')
    n = n[valid] / lengths[valid, None]
    n[n[:, 1] > 0] *= -1
    offsets = (a[valid]*n).sum(axis=1)
    hits = np.abs(points@n.T - offsets) < .009
    counts = hits.sum(axis=0)
    best = counts.argmax()
    on = points[hits[:, best]]
    if len(on) < max(80, len(points) * .26):
        raise Rejected('weak_plane')
    # The tray often exposes only a thin band. Require spread along two
    # directions as well as support, so a single rim cannot define the floor.
    sigma = np.linalg.svd(on-on.mean(axis=0), compute_uv=False)/np.sqrt(len(on))
    if sigma[0] < .05 or sigma[1] < .015:
        raise Rejected('narrow_plane')
    up = n[best]
    # A well-measured vertical box face adds a perpendicular constraint.
    # Ignore top faces and reject normals inconsistent with the depth votes.
    walls = []
    for obj in poses:
        if obj.label != 'box' or obj.score < .3:
            continue
        try:
            face, _ = plane(center_cloud(obj, depth, k))
        except Rejected:
            continue
        if abs(face @ up) < .30 and face @ unit(obj.position) < -.5:
            walls.append(face * (face @ up))
    if walls:
        up = unit(up - np.mean(walls, axis=0))
    level = np.median(on @ up)
    residual = np.abs(points @ up - level)
    if (up[1] > -.72 or level > -.06 or
            (residual < .012).sum() < max(80, len(points) * .26)):
        raise Rejected('weak_plane')
    return up, level


def center_cloud(obj, depth, k):
    x0, y0, x1, y1 = map(float, obj.bbox)
    w, h = x1-x0, y1-y0
    return cloud(depth, k, (x0+.32*w, y0+.28*h, x1-.32*w, y1-.28*h), 3)


def unit(vector):
    length = np.linalg.norm(vector)
    if length < 1e-6:
        raise Rejected('degenerate_axis')
    return vector / length


def box_corner(obj, up, floor, points, center):
    """Fit two visible perpendicular faces with the table normal held fixed."""
    ray = unit(obj.position.astype(float))
    forward = unit(-ray + up * (ray @ up))
    lateral = np.cross(up, forward)
    # Fit in the horizontal plane, ignoring the table and remote background.
    z = np.median(center[:, 2])
    pts = points[(np.abs(points[:, 2] - z) < .17) & (points @ up - floor > .02)]
    if len(pts) < 200:
        return None
    sub = pts[::max(1, len(pts)//800)]
    theta = np.deg2rad(np.arange(16., 75., 2.))[:, None]
    left = np.cos(theta)*forward - np.sin(theta)*lateral
    right = np.sin(theta)*forward + np.cos(theta)*lateral
    a, b = sub @ left.T, sub @ right.T
    dx, dy = np.percentile(a, 94, axis=0) - a, np.percentile(b, 94, axis=0) - b
    distance = np.minimum(dx, dy)
    # An L shape must explain substantially more than a single flat face.
    score = np.maximum(0., 1. - (distance/.009)**2).mean(axis=0)
    best = score.argmax()
    if score[best] < .35:
        return None
    normals = np.array([left[best], right[best]])
    coords = pts @ normals.T
    offsets = np.percentile(coords, 94, axis=0)
    for _ in range(2):
        dist = offsets - coords
        mask = (np.abs(dist) < .009) & (dist[:, ::-1] > .01)
        if mask.sum(axis=0).min() < max(80, len(pts)*.13):
            return None
        offsets = np.array([np.median(coords[mask[:, i], i]) for i in (0, 1)])
    dist = offsets - coords
    extents = np.array([np.percentile(dist[mask[:, 1-i], i], 99) for i in (0, 1)])
    if min(extents) < .030 or max(extents) > .32:
        return None
    # Require both adjacent faces to reach the corner, with vertical support.
    for i in (0, 1):
        heights = pts[mask[:, i]] @ up - floor
        if (np.percentile(dist[mask[:, i], 1-i], 5) > .026 or
                np.ptp(np.percentile(heights, [5, 95])) < .045):
            return None
    inside = ((dist >= -.010) & (dist < extents + .012)).all(axis=1)
    if inside.mean() < .60:
        return None
    height = np.percentile(pts[inside] @ up - floor, 98)
    position = (offsets - extents/2) @ normals + up*(floor + height/2)
    # Local width follows the longer side, Z the visible face normal.
    short = int(extents.argmin())
    front = normals[short]
    dims = np.array([extents[1-short], height, extents[short]])
    return front, position, dims


def side_thickness(points, front, right, up, face, lo, hi, ray):
    """Measure a narrow adjacent face missed by the symmetric corner search."""
    # Only the edge facing the camera can expose its side.
    sign = 1 if right @ ray < 0 else -1
    edge = hi if sign > 0 else lo
    if abs(right @ ray) < .20:
        return None
    behind = face - points @ front
    side = points[(np.abs(points @ right - edge) < .012) & (behind > .010)]
    try:
        normal, offset = plane(side)
    except Rejected:
        return None
    if normal @ (sign * right) < .97:
        return None
    side = side[np.abs(side @ normal - offset) < .007]
    if len(side) < 80 or np.ptp(np.percentile(side @ up, [5, 95])) < .045:
        return None
    near, far = np.percentile(face - side @ front, [5, 95])
    if near > .026 or not .03 < far < .32 or far-near < .023:
        return None
    return float(far)


def refine(obj, depth, k, table):
    """Y points up. Z points toward the camera on the selected face or radial plane."""
    up, floor = table
    alignment = np.abs(obj.rotation.T @ up)
    vertical = int(alignment.argmax()) if obj.label == 'box' else 1
    if alignment[vertical] < .84:
        raise Rejected('not_upright')
    x0, y0, x1, y1 = obj.bbox.astype(float)
    w, h = x1 - x0, y1 - y0
    if min(w, h) < 24 or min(x0, y0) < 2 or x1 >= depth.shape[1]-2 or y1 >= depth.shape[0]-2:
        raise Rejected('small_or_clipped')
    center = center_cloud(obj, depth, k)
    if len(center) < max(40, .36*.44*w*h / 9 * .28):
        raise Rejected('few_depth_pixels')
    z = np.median(center[:, 2])
    if not .50 < z / obj.position[2] < 1.80:
        raise Rejected('depth_disagreement')
    points = cloud(depth, k, obj.bbox, max(2, int(min(w, h) / 100)))
    heights = points @ up - floor
    points = points[(heights > .009) & (heights < 1.6*h*z/k[1, 1])]
    if len(points) < 60:
        raise Rejected('no_support')

    if obj.label == 'box':
        corner = box_corner(obj, up, floor, points, center)
        if corner is not None:
            front, position, size = corner
            right = np.cross(up, front)
            height = size[1]
            status = 'box+faces'
        else:
            measured, _ = plane(center)
            if abs(measured @ up) > .23:
                raise Rejected('tilted_face')
            front = unit(measured - up * (measured @ up))
            right = np.cross(up, front)
            face = np.median(center @ front)
            face_pts = points[np.abs(points @ front - face) < .012]
            if len(face_pts) < 80 or front @ unit(obj.position) > -.50:
                raise Rejected('weak_face')
            left, right_edge = np.percentile(face_pts @ right, [1, 99])
            width = right_edge - left
            height = np.percentile(face_pts @ up, 99) - floor
            thickness = side_thickness(points, front, right, up, face, left, right_edge,
                                       unit(obj.position))
            status = 'box+faces'
            if thickness is None:
                # Select the model dimension aligned with the measured front.
                horizontal = [i for i in range(3) if i != vertical]
                thick_axis = max(horizontal, key=lambda i: abs(obj.rotation[:, i] @ front))
                thickness = float(obj.size[thick_axis])
                status = 'box+prior'
            position = (right * ((left + right_edge) / 2) + up * (floor + height/2)
                        + front * (face - thickness/2))
            size = np.array([width, height, thickness])
    else:
        # Axial twist is unobservable. Use the sight line as a drawing convention.
        ray = unit(obj.position.astype(float))
        front = unit(-ray + up * (ray @ up))
        right = np.cross(up, front)
        if np.median(abs(center[:, 2] - z)) > .018:
            raise Rejected('depth_spread')
        # At the image edges the projected axis leans. Remove its horizontal
        # span before converting silhouette width to a physical radius.
        center_uv = (obj.bbox[:2].astype(float) + obj.bbox[2:]) * .5
        axis = (k @ up)[:2] - up[2]*center_uv
        lean = abs(axis[0]) / max(abs(axis[1]), 1.)
        diameter_px = max(.55*w, w - lean*max(h-.5*w, 0.))
        radius = diameter_px * z / (2 * k[0, 0])
        if not .012 < radius < .13:
            raise Rejected('bad_radius')
        mid_x = np.median(center @ right)
        front_offset = np.median(center @ front)
        near = ((np.abs(points @ right - mid_x) < 1.12*radius)
                & (np.abs(points @ front - front_offset) < 1.6*radius))
        if near.sum() < 60:
            raise Rejected('weak_surface')
        height = np.percentile(points[near] @ up, 99) - floor
        position = (right * mid_x + up * (floor + height/2)
                    + front * (front_offset - radius))
        size = np.array([2*radius, height, 2*radius])
        status = 'axial'
    rotation = np.column_stack([right, up, front])
    height_ratio = height / obj.size[vertical]
    # For two perpendicular faces the measured extents and reprojection
    # constrain the box even if the model sorted its size axes incorrectly.
    low, high = (.45, 2.25) if status == 'box+faces' else (.58, 1.65)
    if min(size) <= .01 or not low < height_ratio < high:
        raise Rejected('bad_extent')
    result = replace(obj, rotation=rotation, position=position, size=size)
    # Reject floating/background candidates and inconsistent depth surfaces.
    uv = project(corners(result), k)
    lo, hi = uv.min(axis=0), uv.max(axis=0)
    overlap = np.maximum(0., np.minimum(hi, [x1, y1])-np.maximum(lo, [x0, y0])).prod()
    iou = overlap / (w*h + (hi-lo).prod() - overlap)
    if iou < .5 or abs(hi[1]-y1) > .23*h:
        raise Rejected('reprojection')
    return result, status


def local_support(obj, depth, k):
    """Look for a smaller support surface at the foot of a single object."""
    x0, y0, x1, y1 = obj.bbox.astype(float)
    w, h = x1-x0, y1-y0
    if w < 24 or h < 24:
        raise Rejected('small_or_clipped')
    window = (x0-.8*w, y1-.10*h, x1+.8*w, y1+.55*h)
    points = cloud(depth, k, window, max(3, int(w/45)))
    return plane(points, table=True)


class Tabletop:
    """Only the support plane is shared. Each object has independent depth data."""
    def __init__(self):
        self.table = None

    def apply(self, poses, depth, k):
        try:
            try:
                normal, offset = support_plane(depth, k)
            except Rejected as exc:
                if not poses or str(exc) == 'few_depth_pixels':
                    raise
                normal, offset = bin_support(poses, depth, k)
            if self.table:
                old_n, old_d = self.table
                if normal @ old_n > .985 and abs(offset - old_d) < .035:
                    normal = unit(.80 * old_n + .20 * normal)
                    offset = .80 * old_d + .20 * offset
            self.table = normal, offset
        except (Rejected, np.linalg.LinAlgError) as exc:
            self.table = None
            failure = str(exc)
        results = []
        for obj in poses:
            try:
                table = self.table
                if table is None:
                    try:
                        table = local_support(obj, depth, k)
                    except Rejected:
                        results.append((None, failure))
                        continue
                results.append(refine(obj, depth, k, table))
            except (Rejected, ValueError, np.linalg.LinAlgError) as exc:
                results.append((None, str(exc)))
        return results

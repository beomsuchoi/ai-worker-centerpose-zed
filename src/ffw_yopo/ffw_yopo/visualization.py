"""Render in source pixels with the source rectified projection matrix."""
import warnings

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import EDGES, corners, project

COLORS = {'bottle': (50, 230, 255), 'can': (255, 207, 73), 'box': (155, 245, 105),
          'laptop': (243, 191, 83), 'cup': (184, 139, 255)}
AXES = [(30, 30, 255), (0, 255, 0), (255, 70, 25)]
WHITE = (248, 248, 248)
DARK = (28, 22, 18)


def _text(img, s, point, scale, color=WHITE):
    cv2.putText(img, s, point, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0),
                3, cv2.LINE_AA)
    cv2.putText(img, s, point, cv2.FONT_HERSHEY_SIMPLEX, scale, color,
                1, cv2.LINE_AA)


def rpy_degrees(pose):
    with warnings.catch_warnings():
        warnings.filterwarnings('ignore', message='Gimbal lock detected.*')
        return Rotation.from_matrix(pose.rotation).as_euler('xyz', degrees=True)


def draw(image, k, poses, fps, latency_ms, statuses=None, *, mode=None):
    out = image.copy()
    h, w = out.shape[:2]
    size = min(1.25, max(0.55, w / 1280))
    tags = []
    for i, det in enumerate(poses, 1):
        color = COLORS.get(det.label, WHITE)
        length = min(0.12, max(0.025, np.max(det.size) * 0.50))
        axes = det.position + det.rotation.T * length
        pts = np.vstack([corners(det), det.position, axes])
        # An edge crossing the near plane cannot be projected as a segment.
        valid = pts[:, 2] > 0.001
        pixels = np.zeros((12, 2), dtype=np.int32)
        pixels[valid] = np.rint(project(pts[valid], k)).clip(-100000, 100000).astype(np.int32)
        for a, b in EDGES:
            if valid[a] and valid[b]:
                cv2.line(out, pixels[a], pixels[b], color, 2, cv2.LINE_AA)
        for j, axis in enumerate(AXES, 9):
            if valid[j]:
                cv2.arrowedLine(out, pixels[8], pixels[j], axis, 3, cv2.LINE_AA,
                                tipLength=0.21)
        cv2.circle(out, pixels[8], 4, WHITE, -1, cv2.LINE_AA)
        label = f'{det.track_id or i}  {det.label.upper()}  {det.score:.2f}'
        if statuses is not None:
            label += '  ' + statuses[i - 1]
        tw = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .6 * size, 1)[0][0]
        x = max(3, min(int(det.bbox[0]), w - tw - 9))
        y = max(int(68 * size), min(int(det.bbox[1]) - 8, h - 6))
        while any(x < a + c + 5 and x + tw + 5 > a and abs(b-y) < 24*size
                  for a, b, c, _, _ in tags):
            y += int(26*size)
        tags.append((x, y, tw, label, color))
    for x, y, tw, label, color in tags:
        cv2.rectangle(out, (x-3, y-int(18*size)), (x+tw+3, y+4), DARK, -1)
        _text(out, label, (x, y), .60 * size, color)

    bar = int(42 * size)
    cv2.rectangle(out, (0, 0), (w, bar), DARK, -1)
    mode = mode or ('YOPO + ZED' if statuses is not None else 'YOPO')
    noun = 'object' if len(poses) == 1 else 'objects'
    title = (f'{mode}    {len(poses)} {noun}    {fps:.1f} FPS    '
             f'{latency_ms:.0f} ms')
    if statuses is not None:
        title += f'   depth {len(poses) - statuses.count("RGB")}/{len(poses)}'
    _text(out, title, (12, int(28 * size)), .61 * size)
    if statuses is not None and w >= 900:
        _text(out, 'RGB = uncorrected    AXIAL = twist unknown    PRIOR = thickness est.',
              (int(w * .53), int(26 * size)), .41 * size)
    for n, name in enumerate('XYZ'):
        _text(out, name, (w - int((114 - 38*n)*size), int(28*size)),
              .7 * size, AXES[n])
    row = int(30 * size)
    top = max(bar, h - row * len(poses))
    if poses:
        out[top:] = (out[top:].astype(np.float32) * .32 + 12).astype(np.uint8)
    for n, det in enumerate(poses):
        rpy = rpy_degrees(det)
        xyz = ' '.join(f'{a:+.3f}' for a in det.position)
        dims = ' x '.join(f'{a:.0f}' for a in det.size * 1000)
        angles = ' '.join(f'{a:+.0f}' for a in rpy)
        source = f' {statuses[n]}' if statuses is not None else ''
        line = (f'{det.track_id or n+1} {det.label} {det.score:.2f}{source}    XYZ m  {xyz}    '
                f'RPY deg  {angles}    size mm  {dims}')
        width = cv2.getTextSize(line, cv2.FONT_HERSHEY_SIMPLEX, 1, 1)[0][0]
        _text(out, line, (8, top + n * row + int(22 * size)),
              min(.57 * size, (w - 20) / width), COLORS.get(det.label, WHITE))
    return out

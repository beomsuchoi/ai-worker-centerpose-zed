"""Conservative per-capture bin model for the SG2 ZED workcell, metres in base_link."""
from dataclasses import replace

import numpy as np

from .geometry import require, rotation, xyz


def registered_points(image, info, tf):
    require(image.encoding == '32FC1' and not image.is_bigendian,
            'Expected registered metric ZED depth')
    require(image.header.frame_id == info.header.frame_id and
            (image.width, image.height) == (info.width, info.height),
            'ZED depth and intrinsics do not match')
    depth = np.ndarray((image.height, image.width), dtype='<f4', buffer=image.data,
                       strides=(image.step, 4))[::2, ::2]
    v, u = np.where(np.isfinite(depth) & (depth > .2) & (depth < 1.6))
    d = depth[v, u]
    k = info.k
    require(k[0] > 0 and k[4] > 0, 'Invalid ZED intrinsics')
    points = np.column_stack(((2*u - k[2])*d/k[0], (2*v - k[5])*d/k[4], d))
    return points @ rotation(tf.rotation).T + xyz(tf.translation)


def observed_bin(points, template, objects=()):
    # Search bands from the front-facing workstation. Require independent rim
    # support across each edge, excluding the central object. No fallback to
    # example dimensions if depth is missing, the bin moves or a wall is hidden.
    x, y, z = points.T
    # Depth pixels on a standing package are not samples of the floor.
    # Exclude the whole projected cuboid, including a 15 mm uncertainty band.
    clear = np.ones(len(z), dtype=bool)
    for center, rot, size in objects:
        half = np.abs(rot[:2]) @ np.asarray(size) / 2 + .015
        clear &= (np.abs(x-center[0]) > half[0]) | (np.abs(y-center[1]) > half[1])
    rim = np.abs(z - template.rim_z) < .045

    def edge(axis, along, lo, hi, span, label):
        buckets = np.linspace(*span, 9)
        values = []
        band = rim & (axis >= lo) & (axis <= hi)
        for a, b in zip(buckets, buckets[1:]):
            vals = axis[band & (along >= a) & (along < b)]
            if len(vals) >= 4:
                values.append(np.median(vals))
        require(len(values) >= 5 and np.std(values) < .023,
                f'ZED cannot localize {label} bin rim')
        return float(np.median(values))

    front = edge(x, y, .33, .46, (-.23, .23), 'near')
    back = edge(x, y, .69, .83, (-.23, .23), 'far')
    left = edge(y, x, .255, .335, (.43, .70), 'left')
    right = edge(y, x, -.335, -.255, (.43, .70), 'right')
    # Offset the inner boundary inward and model a thicker outer barrier.
    pad = .045
    inner = (back - front - 2*pad, left - right - 2*pad)
    require(inner[0] > .19 and inner[1] > .40, 'Insufficient bin opening')
    floor = z[clear & (x > front+.065) & (x < (front+back)/2) &
              (np.abs(y) > .145) & (np.abs(y) < .215)]
    require(len(floor) >= 80, 'No clear view of bin floor')
    floor_z = float(np.median(floor))
    require(abs(floor_z - template.floor_z) < .045, f'Unexpected bin floor height {floor_z:.3f} m, expected {template.floor_z:.3f} m')
    # Never lower the known floor, or reduce the measured rim height.
    floor_z = max(template.floor_z, floor_z)
    rim_z = template.rim_z + .045
    return replace(template, center_xy=((front+back)/2, (left+right)/2), yaw=0.,
                   inner_size=inner, wall_thickness=2*pad, rim_z=rim_z, depth=rim_z-floor_z)

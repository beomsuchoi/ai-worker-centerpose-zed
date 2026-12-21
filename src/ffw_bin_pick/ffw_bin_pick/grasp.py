"""Top-down grasp geometry for objects standing in an open tote (no ROS dependency).

Frames
------
base : robot base_link (z up, origin on the floor).
eef  : end_effector_<l|r>_link. For this gripper (RH-P12-RN) the fingers point along -Z_eef and
       close along +-Y_eef, so a straight-down grasp is eef orientation = Rz(yaw) and the finger
       closing direction in base is (-sin(yaw), cos(yaw), 0).

Gripper numbers (URDF collision meshes, measured in the eef frame)
    open fingertips  : z = +0.020 above the eef origin (towards the wrist)
    finger pads      : z = +0.020 .. +0.075, inner faces at y = +-0.053  -> max opening ~0.106 m
    closed fingertips: z = -0.008 (tips swing down ~2.8 cm while closing)
"""
from dataclasses import dataclass, field
import math

import numpy as np


@dataclass
class GripperGeometry:
    fingertip_offset: float = 0.020    # open fingertip height above the eef origin
    closing_drop: float = 0.008        # how far below the eef origin the tips reach when closed
    max_opening: float = 0.106         # inner distance between open finger pads
    opening_margin: float = 0.010      # required free space beyond the object width


@dataclass
class Tote:
    """Open box sitting on the floor, described in base_link."""

    center_xy: tuple = (0.40, 0.0)
    yaw: float = 0.0                   # rad, tote x axis vs base x axis
    inner_size: tuple = (0.30, 0.50)   # inner length (tote x), width (tote y)
    rim_z: float = 0.347               # top of the walls
    depth: float = 0.095               # rim -> inner floor
    wall_thickness: float = 0.01
    # Optional table the tote stands on (base frame, axis-aligned): dict(x_range, y_range, top_z)
    table: dict = None

    @property
    def floor_z(self):
        return self.rim_z - self.depth

    def to_tote(self, xy):
        # base xy -> tote-frame xy
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        dx, dy = xy[0] - self.center_xy[0], xy[1] - self.center_xy[1]
        return np.array([c * dx + s * dy, -s * dx + c * dy])

    def inside(self, xy, margin=0.0):
        p = self.to_tote(xy)
        return (abs(p[0]) <= self.inner_size[0] / 2 - margin
                and abs(p[1]) <= self.inner_size[1] / 2 - margin)

    def collision_boxes(self):
        """(name, center_xyz, size_xyz, yaw) for the floor block and four walls, ground to rim."""
        lx, ly = self.inner_size
        t = self.wall_thickness
        cx, cy = self.center_xy
        c, s = math.cos(self.yaw), math.sin(self.yaw)

        def world(px, py):
            return (cx + c * px - s * py, cy + s * px + c * py)

        boxes = [('tote_floor', (*world(0, 0), self.floor_z / 2),
                  (lx + 2 * t, ly + 2 * t, self.floor_z))]
        for name, px, py, sx, sy in (
            ('tote_wall_near', -(lx + t) / 2, 0.0, t, ly + 2 * t),
            ('tote_wall_far', (lx + t) / 2, 0.0, t, ly + 2 * t),
            ('tote_wall_left', 0.0, (ly + t) / 2, lx, t),
            ('tote_wall_right', 0.0, -(ly + t) / 2, lx, t),
        ):
            boxes.append((name, (*world(px, py), self.rim_z / 2), (sx, sy, self.rim_z)))
        out = [(n, ctr, size, self.yaw) for n, ctr, size in boxes]
        if self.table:
            (x0, x1), (y0, y1) = self.table['x_range'], self.table['y_range']
            top = float(self.table['top_z'])
            out.append(('tote_table', ((x0 + x1) / 2, (y0 + y1) / 2, top / 2),
                        (x1 - x0, y1 - y0, top), 0.0))
        return out


@dataclass
class GraspSettings:
    object_type: str = 'box'           # 'box' (grip across the shorter side) | 'bottle' (round)
    grasp_depth: float = 0.04          # how far below the object top the open fingertips go
    approach_clearance: float = 0.08   # pregrasp: eef this far above max(rim, object top)
    lift_clearance: float = 0.03       # lift until the object bottom is this far above the rim
    floor_clearance: float = 0.01      # closed fingertips stay this far above the tote floor
    inside_margin: float = 0.02        # object center must be this far inside the inner walls
    max_tilt_deg: float = 25.0         # reject objects whose up axis is tilted more than this
    round_yaw_candidates_deg: list = field(default_factory=lambda: [0.0, 45.0, -45.0, 90.0])
    yaw_bias_deg: float = 0.0          # added to every candidate (e.g. per arm)


@dataclass
class TopDownGrasp:
    position: np.ndarray               # eef origin at the grasp (base)
    yaw_candidates: list               # rad, tried in order
    pregrasp_z: float
    lift_z: float
    top_z: float
    height: float
    width: float                       # object size across the fingers
    up_axis: int
    tilt_deg: float
    bottom_z: float
    object_in_eef: np.ndarray = None   # 4x4, object pose in the eef frame at yaw_candidates[0]


class GraspRejected(Exception):
    pass


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def wrap_half_turn(angle):
    # A two-finger grasp is the same after 180 deg; keep yaw in [-90, 90] deg.
    angle = wrap(angle)
    if angle > math.pi / 2:
        angle -= math.pi
    elif angle < -math.pi / 2:
        angle += math.pi
    return angle


def yaw_for_closing_direction(direction_xy):
    # eef yaw whose finger closing axis (eef +Y) is parallel to direction_xy.
    return wrap_half_turn(math.atan2(-direction_xy[0], direction_xy[1]))


def eef_rotation(yaw, tilt=0.0):
    # Rz(yaw) @ Ry(tilt): tilt leans the fingers about their closing axis (eef +Y), so both
    # fingers stay on the same two faces of the object (used when the vertical grasp is out of
    # reach).
    c, s = math.cos(yaw), math.sin(yaw)
    rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    if not tilt:
        return rz
    ct, st = math.cos(tilt), math.sin(tilt)
    return rz @ np.array([[ct, 0.0, st], [0.0, 1.0, 0.0], [-st, 0.0, ct]])


# Half the gripper body thickness along eef X: a tilted palm dips this * sin(tilt) lower on one
# side, so a tilted grasp goes that much less deep.
PALM_HALF_THICKNESS = 0.03


def tilted_grasp(grasp, yaw, tilt, gripper=None):
    """(eef position, pregrasp position) for the grasp leaned by `tilt` about the closing axis.

    The open fingertips' center stays where the vertical grasp puts it (less the palm dip), the
    approach runs along the fingers and starts at the grasp's pregrasp height.
    """
    gripper = gripper or GripperGeometry()
    rot = eef_rotation(yaw, tilt)
    tips = np.asarray(grasp.position, dtype=float) + np.array([0.0, 0.0,
                                                               gripper.fingertip_offset])
    tips[2] += PALM_HALF_THICKNESS * abs(math.sin(tilt))
    eef = tips - rot @ np.array([0.0, 0.0, gripper.fingertip_offset])
    axis = rot @ np.array([0.0, 0.0, 1.0])            # from the fingers towards the wrist
    distance = max(0.0, grasp.pregrasp_z - eef[2]) / max(axis[2], 0.2)
    return eef, eef + axis * distance


def compute_topdown_grasp(center, rotation, size, tote, settings, gripper=GripperGeometry()):
    """Straight-down grasp for an upright object.

    center   : (3,) cuboid center in base
    rotation : (3,3) cuboid orientation in base (columns = object axes)
    size     : (3,) cuboid edge lengths along the object axes
    """
    center = np.asarray(center, dtype=float)
    rotation = np.asarray(rotation, dtype=float)
    size = np.asarray(size, dtype=float)

    up_axis = int(np.argmax(np.abs(rotation[2, :])))
    tilt = math.degrees(math.acos(min(1.0, abs(rotation[2, up_axis]))))
    if tilt > settings.max_tilt_deg:
        raise GraspRejected(f'object is tilted {tilt:.0f} deg (> {settings.max_tilt_deg:.0f}); '
                            'only upright objects can be picked from above')

    height = float(size[up_axis])
    top_z = float(center[2] + height / 2)
    bottom_z = float(center[2] - height / 2)
    horizontal = [k for k in range(3) if k != up_axis]

    if not tote.inside(center[:2], settings.inside_margin):
        raise GraspRejected(f'object center ({center[0]:.3f}, {center[1]:.3f}) is not inside the '
                            'tote (check tote_* in the calibration YAML)')

    if settings.object_type == 'bottle':
        width = float(min(size[horizontal]))
        base = math.radians(settings.yaw_bias_deg)
        yaws = [wrap_half_turn(base + math.radians(a)) for a in settings.round_yaw_candidates_deg]
    elif settings.object_type == 'box':
        narrow = min(horizontal, key=lambda k: size[k])
        wide = max(horizontal, key=lambda k: size[k])
        width = float(size[narrow])
        axis = rotation[:2, narrow]
        if np.linalg.norm(axis) < 1e-6:
            raise GraspRejected('cannot get the box orientation in the horizontal plane')
        yaw = yaw_for_closing_direction(axis / np.linalg.norm(axis))
        yaws = [yaw]
        # Fall back to gripping across the long side only if it also fits.
        if size[wide] + gripper.opening_margin <= gripper.max_opening:
            yaws.append(wrap_half_turn(yaw + math.pi / 2))
    else:
        raise GraspRejected(f'unknown object_type {settings.object_type!r}')

    if width + gripper.opening_margin > gripper.max_opening:
        raise GraspRejected(f'object is {width * 100:.1f} cm across the fingers; the gripper '
                            f'opens {gripper.max_opening * 100:.1f} cm')

    eef_z = top_z - settings.grasp_depth - gripper.fingertip_offset
    min_eef_z = tote.floor_z + settings.floor_clearance + gripper.closing_drop
    eef_z = max(eef_z, min_eef_z)

    pregrasp_z = max(tote.rim_z, top_z) + settings.approach_clearance
    # Lift until the object's bottom clears the rim (the object rises with the eef).
    lift_z = eef_z + max(0.0, tote.rim_z + settings.lift_clearance - bottom_z)
    lift_z = max(lift_z, pregrasp_z)

    position = np.array([center[0], center[1], eef_z])
    grasp = TopDownGrasp(
        position=position, yaw_candidates=yaws, pregrasp_z=pregrasp_z, lift_z=lift_z,
        top_z=top_z, height=height, width=width, up_axis=up_axis, tilt_deg=tilt,
        bottom_z=bottom_z,
    )
    grasp.object_in_eef = object_in_eef(grasp, yaws[0], center, rotation)
    return grasp


def object_in_eef(grasp, yaw, center, rotation, tilt=0.0, position=None):
    # Object pose relative to the eef at the grasp, for attaching it to the gripper.
    t_eef = np.eye(4)
    t_eef[:3, :3] = eef_rotation(yaw, tilt)
    t_eef[:3, 3] = grasp.position if position is None else position
    t_obj = np.eye(4)
    t_obj[:3, :3] = rotation
    t_obj[:3, 3] = center
    return np.linalg.inv(t_eef) @ t_obj


def rotation_to_quaternion(r):
    # (3,3) -> [x, y, z, w]
    r = np.asarray(r, dtype=float)
    tr = np.trace(r)
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x = 0.25 * s, (r[2, 1] - r[1, 2]) / s
        y, z = (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = math.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2
        w, x = (r[2, 1] - r[1, 2]) / s, 0.25 * s
        y, z = (r[0, 1] + r[1, 0]) / s, (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = math.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2
        w, x = (r[0, 2] - r[2, 0]) / s, (r[0, 1] + r[1, 0]) / s
        y, z = 0.25 * s, (r[1, 2] + r[2, 1]) / s
    else:
        s = math.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2
        w, x = (r[1, 0] - r[0, 1]) / s, (r[0, 2] + r[2, 0]) / s
        y, z = (r[1, 2] + r[2, 1]) / s, 0.25 * s
    q = np.array([x, y, z, w])
    return q / np.linalg.norm(q)


def quaternion_to_rotation(q):
    x, y, z, w = np.asarray(q, dtype=float) / np.linalg.norm(q)
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])

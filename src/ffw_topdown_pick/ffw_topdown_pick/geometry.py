"""SG2 tool axes, measured cuboids, scene and reference posture. Lengths in m."""
from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
import yaml

from ffw_bin_pick.grasp import (
    GraspSettings, GripperGeometry, TopDownGrasp, Tote, wrap_half_turn,
    yaw_for_closing_direction,
)


# Columns of the task tool frame in end_effector_{l,r}_link. The SG2 fingers
# extend from the wrist along -Z_eef. The tool origin stays at the same TCP.
EEF_TOOL = Rotation.from_euler('y', math.pi / 2).as_matrix()
DOWN = np.array([0., 0., -1.])
MIRROR = np.array([1, -1, -1, 1, -1, 1, -1])


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def arm_names(side):
    return [f'arm_{side}_joint{i}' for i in range(1, 8)]


def tool_pose(yaw):
    closing = np.array([-math.sin(yaw), math.cos(yaw), 0.])
    return np.column_stack((DOWN, closing, np.cross(DOWN, closing)))


def eef_pose(yaw):
    return tool_pose(yaw) @ EEF_TOOL.T


def read_scene(path):
    c = yaml.safe_load(Path(path).read_text())['find_init']['ros__parameters']
    left = np.asarray(c['park_left'], dtype=float)
    require(left.shape == (7,) and np.isfinite(left).all(), 'Invalid park_left')
    ref = {'lift_joint': 0., 'head_joint1': .6951, 'head_joint2': 0.,
           'gripper_l_joint1': 0., 'gripper_r_joint1': 0.}
    for side, q in [('l', left), ('r', left * MIRROR)]:
        ref.update(zip(arm_names(side), q))
    inner, outer = np.array(c['opening_xy']), np.array(c['outer_xy'])
    walls = (outer - inner) / 2
    require(walls.shape == (2,) and min(walls) > 0 and min(inner) > 0
            and abs(walls[0] - walls[1]) < 1e-6, 'Expected rectangular bin with uniform walls')
    tote = Tote(tuple(c['recess_center_xy']), math.radians(c['recess_yaw_deg']),
                tuple(inner), c['rim_z'], c['recess_depth'], float(walls[0]))
    require(len(tote.center_xy) == 2 and np.isfinite([*tote.center_xy, *outer, tote.yaw,
            tote.rim_z, tote.depth]).all() and 0 < tote.depth < tote.rim_z, 'Invalid bin')
    settings = GraspSettings(grasp_depth=c['grasp_depth'], floor_clearance=c['floor_clearance'],
                             approach_clearance=c['hover_clearance'])
    require(.01 <= settings.grasp_depth <= .055 and settings.floor_clearance >= .01
            and .04 <= settings.approach_clearance <= .20, 'Invalid grasp clearances')
    return ref, tote, settings, c.get('measured') is True


def check_init(actual, ref):
    for name, value in ref.items():
        limit = .002 if name == 'lift_joint' else .025
        require(abs(actual.get(name, math.inf) - value) <= limit,
                f'Expected ffw_topdown_init at {name} ({value:.4f})')


@dataclass
class Item:
    center: np.ndarray
    rot: np.ndarray
    size: np.ndarray
    grasp: object
    side: str
    ik_hint: object = None

    def message(self):
        x, y, z = self.grasp.position
        yaw = math.degrees(self.grasp.yaw_candidates[0])
        arm = 'left' if self.side == 'l' else 'right'
        text = f'captured 1 {arm} grasp base_link m: ({x:.4f}, {y:.4f}, {z:.4f})'
        # The UI can only display a single yaw. Leave it blank when either
        # face fits, since the planner chooses the feasible yaw later.
        return text if len(self.grasp.yaw_candidates) > 1 else text + f', yaw={yaw:.2f} deg'


def choose_contact(g, center, rot, size):
    """Target the centre of the pad engagement band of a tall upright box."""
    if size[g.up_axis] < .14:
        return
    up = rot[:, g.up_axis]
    dz = (g.top_z + g.position[2] + .020)/2 - center[2]
    g.position[:2] = center[:2] + up[:2]*dz/up[2]


def lift_candidates(start, max_drop):
    """Prefer staying put; descend only within the SG2 operating window."""
    require(np.isfinite(max_drop) and 0. <= max_drop <= .13,
            'max_lift_drop must be between 0.0 and 0.13 m')
    yield start
    for drop in sorted({.05, .10, float(max_drop)}):
        if -drop < start - .002 and drop <= max_drop:
            yield -drop


def contact_from_cuboid(center, rot, size, settings, rim_z):
    """Build a vertical TCP target from the measured cuboid alone.

    The projected 2D bounding box does not describe contact with a 3D wall.
    Keep the full rotated cuboid in MoveIt for swept collision checks.
    """
    up = int(np.argmax(np.abs(rot[2])))
    short, long = sorted((j for j in range(3) if j != up), key=lambda j: size[j])
    yaw = yaw_for_closing_direction(rot[:2, short])
    tool = GripperGeometry()
    yaws = [yaw]
    if size[long] + tool.opening_margin <= tool.max_opening:
        yaws.append(wrap_half_turn(yaw + math.pi / 2))
    h = float(size[up])
    top, bottom = center[2] + h/2, center[2] - h/2
    tcp = center.copy()
    tcp[2] = top - settings.grasp_depth - tool.fingertip_offset
    high = center[2] + np.abs(rot[2]) @ size / 2
    pre = max(rim_z, high) + settings.approach_clearance
    g = TopDownGrasp(
        position=tcp, yaw_candidates=yaws, pregrasp_z=pre,
        lift_z=max(pre, tcp[2] + rim_z + settings.lift_clearance - bottom),
        top_z=top, bottom_z=bottom, height=h, width=float(size[short]), up_axis=up,
        tilt_deg=math.degrees(math.acos(min(1., abs(rot[2, up])))))
    choose_contact(g, center, rot, size)
    return g


def select_item(cuboids, tote, settings, arm):
    # The UI captures a coordinate without waiting for the depth-based bin fit.
    require(len(cuboids) > 0, 'No CenterPose detections')
    for p, rot, size in cuboids:
        require(np.isfinite([*p, *size, *rot.flat]).all() and min(size) > 0,
                'Invalid CenterPose cuboid')
    index = min(range(len(cuboids)),
                key=lambda j: np.linalg.norm(tote.to_tote(cuboids[j][0][:2])))
    p, rot, size = cuboids[index]
    side = ('l' if p[1] >= 0 else 'r') if arm == 'auto' else arm[0]
    g = contact_from_cuboid(p, rot, size, settings, tote.rim_z)
    item = Item(p, rot, size, g, side)
    return item, [obj for i, obj in enumerate(cuboids) if i != index]


def coordinate_heights(item, settings):
    """Plan a down-and-back preview relative to the detected object alone."""
    top = item.center[2] + float(abs(item.rot[2]) @ item.size) / 2
    item.grasp.pregrasp_z = top + settings.approach_clearance
    item.grasp.lift_z = item.grasp.pregrasp_z


def prepare_execution(item, tote, settings):
    """Apply the measured scene to the captured point without shifting the grasp."""
    tool = GripperGeometry()
    g = item.grasp
    require(g.width + tool.opening_margin <= tool.max_opening,
            'Target is too wide for the parallel gripper')
    if tote is None:
        coordinate_heights(item, settings)
        return
    require(tote.inside(item.center[:2]), 'Target centre outside the observed bin')
    require(g.position[2] - tool.closing_drop >= tote.floor_z + settings.floor_clearance,
            'Insufficient fingertip clearance from the floor')
    g.pregrasp_z = max(g.pregrasp_z, tote.rim_z + settings.approach_clearance)
    g.lift_z = max(g.pregrasp_z, g.position[2] + tote.rim_z + settings.lift_clearance - g.bottom_z)


def capture_ik(item, description, ref, max_drop, deadline):
    """Local kinematics only. The seed never authorizes or sends a trajectory."""
    import time
    g = item.grasp
    pre = np.r_[g.position[:2], g.pregrasp_z]
    for height in lift_candidates(ref['lift_joint'], max_drop):
        fk = ArmFK(description, item.side, height)
        seed = [ref[n] for n in fk.names]
        for angle in g.yaw_candidates:
            for yaw in (angle + math.pi, angle):
                if time.monotonic() >= deadline:
                    return None
                pair = fk.vertical_seed(pre, g.position, yaw, seed)
                if pair is not None:
                    item.ik_hint = (description, height, yaw, g.pregrasp_z, pair)
                    return height, yaw, pair
    return None


def xyz(values):
    return np.array([values.x, values.y, values.z])


def rotation(q):
    values = [q.x, q.y, q.z, q.w]
    require(abs(np.linalg.norm(values) - 1.) < .01, 'Invalid orientation')
    return Rotation.from_quat(values).as_matrix()


def transform_objects(detections, trans, rot):
    return [(rot @ xyz(d.bbox.center.position) + trans,
             rot @ rotation(d.bbox.center.orientation), xyz(d.bbox.size))
            for d in detections]


class ArmFK:
    """Verify sampled Pilz trajectories against the description used by move_group."""

    def __init__(self, description, side, lift):
        root = ET.fromstring(description)
        self.names = arm_names(side)
        self.chain = []
        self.limits = []
        parent = 'base_link'
        for name in ['lift_joint', *self.names, f'end_effector_{side}_joint']:
            joint = root.find(f"joint[@name='{name}']")
            require(joint is not None and joint.find('parent').get('link') == parent,
                    f'Unexpected SG2 chain at {name}')
            parent = joint.find('child').get('link')
            origin = joint.find('origin')
            offset = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
            fixed = Rotation.from_euler('xyz', np.fromstring(
                origin.get('rpy', '0 0 0'), sep=' ')).as_matrix()
            axis = joint.find('axis')
            axis = np.fromstring(axis.get('xyz'), sep=' ') if axis is not None else None
            if name in self.names:
                limit = joint.find('limit')
                self.limits.append((float(limit.get('lower')), float(limit.get('upper'))))
            if name == 'lift_joint':
                offset += fixed @ axis * lift
                axis = None
            if name.endswith('_joint') and name.startswith('end_effector'):
                axis = None
                require(offset[2] < -.20 and np.allclose(fixed, np.eye(3)), 'Unexpected TCP')
            self.chain.append((offset, fixed, axis))

    def check_bounds(self, joints):
        bounds = np.asarray(self.limits)
        require(np.all(joints >= bounds[:, 0] - 1e-7) and
                np.all(joints <= bounds[:, 1] + 1e-7), 'Outside SG2 URDF joint limits')

    def poses(self, joints):
        q = np.atleast_2d(joints)
        p = np.zeros((len(q), 3))
        r = np.broadcast_to(np.eye(3), (len(q), 3, 3))
        i = 0
        for offset, fixed, axis in self.chain:
            p += r @ offset
            r = r @ fixed
            if axis is not None:
                r = r @ Rotation.from_rotvec(q[:, i, None] * axis).as_matrix()
                i += 1
        return p, r

    def vertical_seed(self, top, bottom, yaw, initial):
        """Solve upward from the harder endpoint to choose a continuous IK branch.
        The result is a planning seed only. Pilz still validates both LIN paths."""
        lower, upper = np.asarray(self.limits).T
        target = eef_pose(yaw)
        q = np.clip(np.asarray(initial), lower+.012, upper-.012)
        for i, xyz in enumerate(np.linspace(bottom, top, 6)):
            prev = q.copy()

            def residual(values):
                pos, rot = self.poses(values)
                angle = Rotation.from_matrix(rot[0] @ target.T).as_rotvec()
                return np.r_[pos[0]-xyz, .22*angle, .0004*(values-prev)]

            fit = least_squares(residual, q, bounds=(lower+.01, upper-.01),
                                max_nfev=60, gtol=1e-9)
            if np.linalg.norm(fit.fun[:6]) > .0003:
                return None
            q = fit.x
            if i == 0:
                grasp_joints = q.tolist()
        return q.tolist(), grasp_joints

    def check_line(self, joints, start, end, yaw):
        self.check_bounds(joints)
        p, r = self.poses(joints)
        require(np.max(np.linalg.norm(p[:, :2] - start[:2], axis=1)) <= .003,
                'LIN XY drift exceeds 3 mm')
        require(np.linalg.norm(p[0] - start) <= .003 and np.linalg.norm(p[-1] - end) <= .003,
                f'LIN endpoint mismatch {np.round(p[0]-start,5)} to {np.round(p[-1]-end,5)}')
        require(np.all(np.diff(p[:, 2]) * np.sign(end[2] - start[2]) >= -.0002),
                'LIN reverses direction')
        err = Rotation.from_matrix(tool_pose(yaw).T @ (r @ EEF_TOOL)).magnitude()
        require(np.max(err) < .02, 'Tool +X or grasp yaw changed during LIN')

    def check_transfer(self, joints, start, end, yaw):
        """A loaded LIN traverse must keep the TCP level and the hand pointing down."""
        self.check_bounds(joints)
        p, r = self.poses(joints)
        delta = end - start
        alpha = ((p - start) @ delta) / (delta @ delta)
        line = start + np.clip(alpha, 0., 1.)[:, None] * delta
        require(np.linalg.norm(p[0] - start) <= .003 and np.linalg.norm(p[-1] - end) <= .003
                and np.max(np.linalg.norm(p - line, axis=1)) <= .003,
                'Loaded transfer left the horizontal LIN path')
        err = Rotation.from_matrix(tool_pose(yaw).T @ (r @ EEF_TOOL)).magnitude()
        require(np.max(err) < .02, 'Tool orientation changed during loaded transfer')

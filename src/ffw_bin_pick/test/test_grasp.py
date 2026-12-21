import math

from ffw_bin_pick.grasp import (
    compute_topdown_grasp,
    eef_rotation,
    GraspRejected,
    GraspSettings,
    object_in_eef,
    quaternion_to_rotation,
    rotation_to_quaternion,
    Tote,
    yaw_for_closing_direction,
)
import numpy as np
import pytest

TOTE = Tote(center_xy=(0.40, 0.0), inner_size=(0.30, 0.50), rim_z=0.347, depth=0.095)


def rz(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])


def upright(deg=0.0):
    # CenterPose-like object frame: object y axis up.
    return rz(deg) @ np.array([[1.0, 0, 0], [0, 0, -1.0], [0, 1.0, 0]])


def standing(height, center_xy=(0.40, 0.10)):
    return np.array([center_xy[0], center_xy[1], TOTE.floor_z + height / 2])


def test_box_grasp_heights_and_yaw():
    size = np.array([0.08, 0.11, 0.05])          # x=8 cm, height 11 cm (object y), z=5 cm
    g = compute_topdown_grasp(standing(0.11), upright(30.0), size, TOTE,
                              GraspSettings(object_type='box', grasp_depth=0.04))
    assert g.up_axis == 1 and g.tilt_deg < 1e-6
    assert g.top_z == pytest.approx(TOTE.floor_z + 0.11)
    assert g.position[2] == pytest.approx(g.top_z - 0.04 - 0.020)
    assert g.width == pytest.approx(0.05)
    # fingers must close along the box's narrow axis (object z rotated by 30 deg)
    closing = eef_rotation(g.yaw_candidates[0])[:, 1]
    narrow = upright(30.0)[:, 2]
    assert abs(abs(closing @ narrow) - 1.0) < 1e-9
    # the object bottom ends above the rim after the lift
    lifted_bottom = g.bottom_z + (g.lift_z - g.position[2])
    assert lifted_bottom >= TOTE.rim_z + 0.03 - 1e-9
    assert g.pregrasp_z >= max(TOTE.rim_z, g.top_z) + 0.08 - 1e-9


def test_bottle_uses_yaw_candidates_and_floor_clamp():
    size = np.array([0.07, 0.21, 0.07])
    s = GraspSettings(object_type='bottle', grasp_depth=0.30)   # absurd depth -> clamped
    g = compute_topdown_grasp(standing(0.21), upright(), size, TOTE, s)
    assert len(g.yaw_candidates) == 4
    assert g.position[2] == pytest.approx(TOTE.floor_z + s.floor_clearance + 0.008)


def test_rejections():
    s = GraspSettings(object_type='box')
    with pytest.raises(GraspRejected, match='tilted'):
        tilted = rz(0) @ np.array([[1, 0, 0], [0, math.cos(0.8), -math.sin(0.8)],
                                   [0, math.sin(0.8), math.cos(0.8)]])
        compute_topdown_grasp(standing(0.1), tilted, [0.05, 0.05, 0.1], TOTE, s)
    with pytest.raises(GraspRejected, match='inside'):
        compute_topdown_grasp(standing(0.1, (0.80, 0.0)), upright(), [0.05, 0.1, 0.05], TOTE, s)
    with pytest.raises(GraspRejected, match='opens'):
        compute_topdown_grasp(standing(0.1), upright(), [0.15, 0.1, 0.12], TOTE, s)


def test_closing_direction_and_quaternions():
    for deg in (-80, -30, 0, 45, 89):
        d = np.array([math.cos(math.radians(deg)), math.sin(math.radians(deg))])
        y = yaw_for_closing_direction(d)
        assert abs(abs(eef_rotation(y)[:2, 1] @ d) - 1.0) < 1e-9
        assert -math.pi / 2 - 1e-9 <= y <= math.pi / 2 + 1e-9
    r = upright(37.0)
    assert np.allclose(quaternion_to_rotation(rotation_to_quaternion(r)), r)


def test_object_in_eef_roundtrip():
    center = standing(0.11)
    g = compute_topdown_grasp(center, upright(10.0), [0.06, 0.11, 0.05], TOTE,
                              GraspSettings(object_type='box'))
    rel = object_in_eef(g, g.yaw_candidates[0], center, upright(10.0))
    t_eef = np.eye(4)
    t_eef[:3, :3] = eef_rotation(g.yaw_candidates[0])
    t_eef[:3, 3] = g.position
    assert np.allclose((t_eef @ rel)[:3, 3], center)


def test_tote_collision_boxes_cover_walls():
    boxes = dict((n, (c, s)) for n, c, s, _ in TOTE.collision_boxes())
    assert set(boxes) == {'tote_floor', 'tote_wall_near', 'tote_wall_far', 'tote_wall_left',
                          'tote_wall_right'}
    c, s = boxes['tote_wall_near']
    assert c[0] + s[0] / 2 == pytest.approx(0.40 - 0.15)   # inner face of the near wall
    assert s[2] == pytest.approx(TOTE.rim_z)

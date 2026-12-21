import numpy as np
import pytest

from ffw_yopo.geometry import Pose
from ffw_yopo.tabletop import Rejected, Tabletop, refine, support_plane

K = np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]])
TABLE = np.array([0., -1., 0.]), -.15


def scene():
    # Horizontal table y=0.15, visible front z=0.60, height=0.18, width=0.12.
    v, u = np.mgrid[:480, :640]
    depth = np.full(v.shape, np.nan)
    below = v > 240
    depth[below] = 500*.15/(v[below]-240)
    depth[215:366, 270:371] = .6
    obj = Pose('box', .8, np.diag([1., -1., -1.]), np.array([0., .04, .5]),
               np.array([.12, .18, .1]), np.array([270., 215., 370., 365.]))
    return depth, obj


def test_front_is_not_center_or_second_scale():
    z, obj = scene()
    table = support_plane(z, K)
    assert np.allclose(table[0], TABLE[0], atol=1e-4)
    pose, status = refine(obj, z, K, table)
    assert status == 'box+prior'
    assert np.allclose(pose.position, [0., .06, .65], atol=.004)
    assert np.allclose(pose.size, obj.size, atol=.006)
    assert np.isclose(np.linalg.det(pose.rotation), 1.)
    assert obj.position[2] == .5


def test_independent_rejection():
    z, obj = scene()
    invalid = Pose('bottle', .7, obj.rotation, obj.position, obj.size,
                   np.array([70., 20., 140., 160.]))
    pairs = Tabletop().apply([invalid, obj], z, K)
    assert pairs[0] == (None, 'few_depth_pixels')
    assert pairs[1][0] is not None
    bad = np.full_like(z, np.inf)
    assert Tabletop().apply([obj], bad, K) == [(None, 'few_depth_pixels')]
    # A supported box may rest on any face. A 45 degree tilt has no upright axis.
    from scipy.spatial.transform import Rotation
    obj.rotation = Rotation.from_euler('z', 45, degrees=True).as_matrix()
    with pytest.raises(Rejected, match='not_upright'):
        refine(obj, z, K, TABLE)


def test_symmetry_is_explicit():
    z, obj = scene()
    obj.label = 'can'
    result, status = refine(obj, z, K, TABLE)
    assert status == 'axial'
    assert np.allclose(result.rotation[:, 1], TABLE[0])
    assert result.position[2] > .6
    assert result.size[0] == result.size[2]


def test_smaller_support_when_global_table_is_missing(monkeypatch):
    def blocked(*args):
        raise Rejected('weak_plane')

    depth, obj = scene()
    monkeypatch.setattr('ffw_yopo.tabletop.support_plane', blocked)
    pose, status = Tabletop().apply([obj], depth, K)[0]
    assert status == 'box+prior'
    assert np.allclose(pose.position, [0., .06, .65], atol=.005)


def test_two_box_faces_override_bad_thickness_prior():
    from ffw_yopo.tabletop import box_corner
    from scipy.spatial.transform import Rotation
    up, floor = TABLE
    mat = Rotation.from_euler('y', -40, degrees=True).as_matrix() @ np.diag([1., -1., -1.])
    center = np.array([.0, .05, .67])
    w, h, t = .14, .20, .06
    a, b = np.mgrid[-.5:.5:64j, -.5:.5:96j]
    front = np.stack([a*w, b*h, np.full_like(a, t/2)], axis=-1)
    side = np.stack([np.full_like(a, -w/2), b*h, a*t], axis=-1)
    pts = np.vstack([front, side]).reshape(-1, 3) @ mat.T + center
    obj = Pose('box', .86, mat, center, np.array([w, h, .13]),
               np.array([242., 128., 397., 370.]))
    normal, position, size = box_corner(obj, up, floor, pts, pts)
    assert np.allclose(position, center, atol=.006)
    assert np.allclose(size, [w, h, t], atol=.007)
    assert normal @ mat[:, 2] > .99


@pytest.mark.parametrize('order', [(1, 2, 0), (2, 0, 1)])
def test_box_uses_gravity_and_front_to_permute_axes(order):
    z, obj = scene()
    obj.rotation = obj.rotation[:, list(order)]
    obj.size = obj.size[list(order)]
    pose, status = refine(obj, z, K, TABLE)
    assert status == 'box+prior'
    assert np.allclose(pose.size, [.12, .18, .1], atol=.006)
    assert np.allclose(pose.position, [0., .06, .65], atol=.004)
    assert np.allclose(pose.rotation[:, 1], TABLE[0])


def test_bin_floor_excludes_foreground_and_rejects_a_wall():
    from ffw_yopo.tabletop import bin_support
    z, obj = scene()
    # A near rim and a remote wall border a strip of table at the object's foot.
    z[405:] = .35
    z[:330] = 1.8
    z[215:366, 270:371] = .60
    normal, offset = bin_support([obj], z, K)
    assert np.allclose(normal, TABLE[0], atol=.001)
    assert abs(offset-TABLE[1]) < .001
    with pytest.raises(Rejected):
        bin_support([obj], np.full_like(z, .60), K)


def test_secondary_face_must_have_measured_vertical_and_depth_span():
    from ffw_yopo.tabletop import side_thickness
    y, z = np.mgrid[-.08:.07:30j, .60:.68:30j]
    pts = np.column_stack((np.full(y.size, -.05), y.ravel(), z.ravel()))
    args = (np.array([0., 0., -1.]), np.array([1., 0., 0.]), TABLE[0],
            -.60, -.15, -.05, np.array([-.5, 0., .866]))
    assert .070 < side_thickness(pts, *args) < .081
    assert side_thickness(pts[pts[:, 1] < -.06], *args) is None

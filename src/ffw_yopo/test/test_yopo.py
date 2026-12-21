from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from std_msgs.msg import Header

from ffw_yopo.geometry import EDGES, corners, decode, project, rectified_matrix
from ffw_yopo.node import make_detections
from ffw_yopo.visualization import draw


def objects():
    transforms = np.tile(np.eye(4), (5, 1, 1))
    transforms[:, 2, 3] = 0.8
    transforms[:, 0, 3] = [-.3, -.1, .1, .3, 0.]
    transforms[:, :3, :3] = Rotation.from_euler('z', 25, degrees=True).as_matrix()
    sizes = np.tile([.08, .18, .07], (5, 1))
    boxes = [[100*i + 120, 150, 100*i + 170, 350] for i in range(5)]
    return decode([1, 1, 2, 0, 8], [.9] * 5, transforms, sizes, boxes, .30)


def test_rectified_camera_and_projection():
    info = SimpleNamespace(width=1280, height=720, k=[0.]*9,
                           p=[640., 0., 640., 0., 0., 660., 360., 0., 0., 0., 1., 0.])
    k = rectified_matrix(info, 640, 480)
    assert np.allclose(project([[.1, .1, 1.]], k), [[352., 284.]])
    info.p = [0.] * 12
    with pytest.raises(ValueError):
        rectified_matrix(info, 640, 480)


def test_array_preserves_instances_and_pose():
    header = Header(frame_id='left_camera_optical_frame')
    header.stamp.sec = 42
    msg = make_detections(header, objects())
    assert msg.header == header
    assert [d.results[0].hypothesis.class_id for d in msg.detections] == [
        'bottle', 'bottle', 'can', 'box']
    for det, obj in zip(msg.detections, objects()):
        assert det.header == header
        assert det.results[0].hypothesis.score == obj.score
        assert det.results[0].pose.pose == det.bbox.center
        assert det.bbox.center.position.z == .8
        assert det.bbox.size.y == .18
        q = det.bbox.center.orientation
        assert np.allclose(Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(),
                           obj.rotation)
        assert np.allclose(corners(obj).mean(0), obj.position)


def test_reject_bad_outputs():
    transforms = np.tile(np.eye(4), (5, 1, 1))
    transforms[:, 2, 3] = [-1., .2, .2, .3, .4]
    transforms[1, 0, 0] = 2.
    transforms[2, 0, 0] = np.nan
    sizes = np.ones((5, 3))
    sizes[3, 1] = 0.
    assert not decode([1]*5, [1., 1., 1., 1., .29],
                      transforms, sizes, np.ones((5, 4)), .30)
    assert not make_detections(Header(), []).detections


def test_overlay():
    im = np.zeros((480, 640, 3), np.uint8)
    k = np.array([[500, 0, 320], [0, 500, 240], [0, 0, 1.]])
    out = draw(im, k, objects(), 7., 123.)
    assert not im.any()
    assert len(EDGES) == 12 and out.shape == im.shape
    for pose in objects():
        x, y = np.rint(project(pose.position, k)).astype(int)
        assert out[y, x].min() >= 230
    assert draw(im, k, [], 7., 100.)[:30].any()

def test_depth_failure_preserves_visible_instances():
    from dataclasses import replace
    from ffw_yopo.node import display_poses
    items = objects()
    valid = replace(items[1], position=np.array([.1, .1, .6]))
    pairs = [(None, 'weak_plane'), (valid, 'axial'),
             (None, 'few_depth_pixels'), (items[3], 'box+prior')]
    shown, tags = display_poses(items, pairs)
    assert tags == ['RGB', 'AXIAL', 'RGB', 'PRIOR']
    assert shown[0] is items[0] and shown[1] is valid
    assert shown[2] is items[2] and shown[3] is items[3]
    raw, tags = display_poses(items, [(None, 'unmatched_stamp')] * 4)
    assert raw == items and tags == ['RGB'] * 4
    assert display_poses([], []) == ([], [])


def test_selection_needs_current_frame_and_expires():
    from dataclasses import replace
    from ffw_yopo.selection import Selection
    choose = Selection(.30)
    a, b, *_ = objects()
    low = replace(a, score=.19, position=np.array([0., .02, .79]))
    assert not choose.select([low], 0)
    assert choose.select([a, replace(a, score=.8), b], 10) == [a, b]
    assert choose.select([low], 100_000_000)[0] is low
    assert not choose.select([low], 900_000_000)
    assert choose.select([a], 1_000_000_000)
    assert not choose.select([replace(low, bbox=b.bbox)], 1_100_000_000)
    assert choose.select([a], 1_200_000_000)
    assert not choose.select([], 1_300_000_000)
    assert not choose.select([low], 1_400_000_000)



def test_weak_box_must_be_repeated_and_never_replayed():
    from dataclasses import replace
    from ffw_yopo.selection import Selection
    choose = Selection(.30)
    low = replace(objects()[3], score=.18)
    assert not choose.select([low], 100_000_000)
    assert choose.select([low], 220_000_000) == [low]
    assert not choose.select([], 330_000_000)
    assert not choose.select([low], 440_000_000)
    assert not choose.select([low], 940_000_000)
    assert not choose.select([replace(low, score=.14)], 990_000_000)



def test_recover_only_repeated_candidates_with_two_measured_faces():
    from dataclasses import replace
    from ffw_yopo.node import verify_boxes, display_poses
    from ffw_yopo.selection import Selection
    choose = Selection(.30)
    bottle, _, _, box = objects()
    weak = replace(box, score=.10)
    assert choose.select([bottle, weak], 10) == [bottle]
    assert choose.pending == []
    raw = choose.select([bottle, weak], 100_000_000)
    assert raw == [bottle] and choose.pending == [weak]
    for pair in [(None, 'weak_plane'), (weak, 'box+prior')]:
        seen, pairs = verify_boxes(raw, choose.pending, [(bottle, 'axial'), pair])
        assert seen == raw and pairs == [(bottle, 'axial')]
    seen, pairs = verify_boxes(raw, choose.pending, [(bottle, 'axial'), (weak, 'box+faces')])
    assert seen == [bottle, weak] and raw == [bottle]
    assert display_poses(seen, pairs)[1] == ['AXIAL', 'FACES*']
    assert choose.select([], 200_000_000) == [] and choose.pending == []

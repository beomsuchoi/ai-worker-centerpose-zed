"""Offline regression checks. No ROS participants, action clients or hardware."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory as share
from ffw_task_ui.parser import parse_capture
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from ffw_topdown_pick.geometry import prepare_execution, read_scene, select_item


def scene():
    return read_scene(Path(share('ffw_topdown_init')) / 'config' / 'scene.yaml')[1:3]


def test_capture_valid_pose_despite_projected_wall_overlap_and_tilt():
    tote, settings = scene()
    center = np.array([.55, .11, .94])
    rot = Rotation.from_euler('y', 13., degrees=True).as_matrix()
    size = np.array([.19, .08, .26])
    assert not tote.inside(center[:2] + (abs(rot) @ size / 2)[:2])
    item, others = select_item([(center, rot, size)], tote, settings, 'auto')
    assert item.grasp.tilt_deg == pytest.approx(13.)
    assert not others
    point, = parse_capture(item.message())
    assert np.isfinite(point[:3]).all()
    assert item.side == 'l'


def test_width_is_checked_before_execution_not_capture():
    tote, settings = scene()
    target = (np.array([.42, 0., .92]), np.eye(3), np.array([.14, .12, .2]))
    item, _ = select_item([target], tote, settings, 'auto')
    assert parse_capture(item.message())
    with pytest.raises(ValueError, match='too wide'):
        prepare_execution(item, tote, settings)


def test_bad_coordinate_is_rejected():
    tote, settings = scene()
    bad = (np.array([np.nan, 0., .92]), np.eye(3), np.array([.10, .08, .2]))
    with pytest.raises(ValueError, match='Invalid CenterPose'):
        select_item([bad], tote, settings, 'auto')


def test_coordinate_preview_uses_object_height_without_bin_or_floor():
    from ffw_topdown_pick.geometry import coordinate_heights
    tote, settings = scene()
    item, _ = select_item([(np.array([.5, .13, .71]), np.eye(3), np.array([.08, .05, .10]))],
                          tote, settings, 'auto')
    position = item.grasp.position.copy()
    coordinate_heights(item, settings)
    assert item.grasp.pregrasp_z == pytest.approx(.76 + settings.approach_clearance)
    assert item.grasp.lift_z == item.grasp.pregrasp_z
    np.testing.assert_allclose(item.grasp.position, position)


def test_centerpose_snapshot_without_raw_depth():
    from collections import deque
    from types import SimpleNamespace
    from unittest.mock import Mock
    from geometry_msgs.msg import Transform
    from vision_msgs.msg import Detection3D, Detection3DArray
    from ffw_topdown_pick.node import PickServer

    tote, settings = scene()
    det = Detection3D()
    det.bbox.center.position.x = .42
    det.bbox.center.position.z = .99
    det.bbox.size.x, det.bbox.size.y, det.bbox.size.z = .08, .05, .11
    msg = Detection3DArray(detections=[det])
    msg.header.frame_id = 'camera'
    buffer = Mock()
    buffer.lookup_transform.return_value.transform = Transform()
    server = SimpleNamespace(detected=msg, frame='', buffer=buffer, fresh=Mock(),
                             arm='auto', tote=tote, scene_tote=None, settings=settings,
                             coordinate_preview=False, use_history=True, recent=deque([msg]),
                             pick_x_offset=.06)
    item, others, scene_tote = PickServer.snapshot(server)
    assert scene_tote is None and not others
    np.testing.assert_allclose(item.center, [.48, 0., .99])
    assert item.grasp.position[0] == pytest.approx(.48)
    assert item.grasp.pregrasp_z == pytest.approx(1.045 + settings.approach_clearance)
    from ffw_topdown_pick.cycle import placement
    dest = placement(item, np.array([.40, .38]), .24, .08)
    assert dest.up[0] == pytest.approx(.48)
    assert dest.release[0] == pytest.approx(.40)

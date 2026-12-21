from dataclasses import replace

import numpy as np
from scipy.spatial.transform import Rotation
from std_msgs.msg import Header

from ffw_yopo.geometry import Pose
from ffw_yopo.node import make_detections
from ffw_yopo.tracking import Tracker


def bottle(x, yaw=0.):
    return Pose('bottle', .9, Rotation.from_euler('y', yaw, degrees=True).as_matrix(),
                np.array([x, .01, .61]), np.array([.06, .18, .06]),
                np.array([300+x*500, 100., 350+x*500, 240.]))


def test_track_order_missing_and_class_isolation():
    tracker = Tracker()
    a, b = bottle(-.1), bottle(.1)
    first = tracker.assign([a, b], 0, 'cam')
    assert [p.track_id for p in first] == [1, 2]
    assert not tracker.assign([], 50_000_000, 'cam')
    later = tracker.assign([b, a], 120_000_000, 'cam')
    assert [p.track_id for p in later] == [2, 1]
    msg = make_detections(Header(), later)
    assert [d.id for d in msg.detections] == ['2', '1']
    assert tracker.assign([replace(a, label='can')], 150_000_000, 'cam')[0].track_id == 3
    assert tracker.assign([a], 710_000_000, 'cam')[0].track_id == 4
    assert tracker.assign([a], 720_000_000, 'other')[0].track_id == 5
    assert tracker.assign([a], 0, 'other')[0].track_id == 6


def test_filter_takes_short_arc_and_resets_after_gaps_and_motion():
    tracker = Tracker()

    def update(x, angle, ns):
        p, = tracker.assign([bottle(x, angle)], ns, 'cam')
        return tracker.smooth(p)

    a = update(.0, 179, 0)
    b = update(.002, -179, 80_000_000)
    assert 0 < b.position[0] < .002
    angle = Rotation.from_matrix(a.rotation.T @ b.rotation).magnitude()
    assert 0 < np.degrees(angle) < 1.
    c = update(.05, 100, 160_000_000)
    assert c.track_id == a.track_id and c.position[0] == .05
    d = update(.051, 98, 500_000_000)
    assert d.position[0] == .051

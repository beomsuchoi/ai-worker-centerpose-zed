"""Read-only YOPO UI. No robot connection is required."""
import json
import os
from types import SimpleNamespace

import pytest
from sensor_msgs.msg import CompressedImage

from ffw_task_ui.yopo_preview import SceneBuffer, YopoPreview


def status(stamp=3, frame='left_optical'):
    return json.dumps(dict(stamp_ns=str(stamp), frame_id=frame, objects=[
        dict(index=i, label=label, accepted=i != 2, reason='axial' if i != 2 else 'weak_plane',
             xyz_m=[.01*i, -.05, .63], rpy_deg=[0., 0., 0.], score=.85)
        for i, label in enumerate(('bottle', 'box', 'can', 'bottle'), 1)]))


def image(stamp):
    msg = CompressedImage(format='jpeg', data=b'jpeg')
    msg.header.frame_id = 'left_optical'
    msg.header.stamp.nanosec = stamp
    return msg


def test_matching_and_stale_input():
    buf = SceneBuffer()
    buf.put_status(status(3, 'other'))
    buf.put_image(image(3))
    buf.put_status(status(2))
    assert buf.latest is None
    buf.put_status(status())
    assert buf.latest.stamp == 3 and len(buf.latest.objects) == 4
    buf.put_image(image(2))
    assert buf.latest.stamp == 3
    buf.put_status(status(4))
    buf.put_image(image(4))
    assert buf.latest.stamp == 4
    assert buf.latest.fresh(5)
    assert not buf.latest.fresh(3)
    assert not buf.latest.fresh(1_000_000_004)
    for i in range(25):
        buf.put_image(image(i + 10))
        buf.put_status(status(i + 40))
    assert len(buf.rows) == len(buf.images) == 6


def test_invalid_coordinates_cannot_replace_a_good_frame():
    buf = SceneBuffer()
    buf.put_status(status(4))
    buf.put_image(image(4))
    bad = json.loads(status(5))
    bad['objects'][0]['xyz_m'][1] = float('nan')
    with pytest.raises(ValueError):
        buf.put_status(json.dumps(bad))
    buf.put_image(image(5))
    assert buf.latest.stamp == 4


@pytest.mark.skipif(not os.getenv('DISPLAY'), reason='Tk display required')
def test_capture_freezes_selection_and_rejects_rgb_only():
    import tkinter as tk
    root = tk.Tk()
    root.withdraw()
    clock = SimpleNamespace(nanoseconds=4)
    node = SimpleNamespace(get_clock=lambda: SimpleNamespace(now=lambda: clock))
    app = YopoPreview(root, node)
    try:
        buf = SceneBuffer()
        buf.put_image(image(3))
        buf.put_status(status(3))
        photo = tk.PhotoImage(master=root, width=10, height=10)
        app.show(buf.latest, photo)
        assert len(app.table.get_children()) == 4
        app.button.invoke()
        buf.put_image(image(4))
        buf.put_status(status(4))
        assert app.captured and app.shown.stamp == 3
        app.table.selection_set('4')
        app.select()
        assert app.selected['label'] == 'bottle' and app.selected['index'] == 4
        app.table.selection_set('2')
        app.select()
        assert app.selected is None
        app.button.invoke()
        assert not app.captured and not app.table.get_children()
        app.show(buf.latest, photo)
        clock.nanoseconds += 1_000_000_000
        app.button.invoke()
        assert not app.captured and app.shown is None
    finally:
        app.close()

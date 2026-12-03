"""Real ROS compressed-image delivery and Tk rendering, isolated from real tasks."""
from io import BytesIO
import os
import threading
import time
import uuid

import pytest

pytestmark = pytest.mark.skipif(os.environ.get('FFW_TASK_UI_INTEGRATION') != '1',
                                reason='explicit mock integration opt-in required')


@pytest.mark.parametrize('reliable', [False, True])
def test_live_xyz_preview_and_task_controls(reliable):
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1'
    assert 1 <= int(os.environ.get('ROS_DOMAIN_ID', '0')) <= 232
    rclpy = pytest.importorskip('rclpy')
    tk = pytest.importorskip('tkinter')
    from PIL import Image, ImageTk
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    from ffw_task_ui.ros_adapter import TaskUiNode
    from ffw_task_ui.task_ui import TaskUi
    from support.mock_server import MockTaskServer

    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('working display required')
    context = Context()
    rclpy.init(context=context)
    namespace = '/preview_test_' + uuid.uuid4().hex
    topic = namespace + '/image/compressed'
    server = MockTaskServer(namespace, context)
    qos = QoSProfile(depth=1, reliability=(ReliabilityPolicy.RELIABLE if reliable
                                          else ReliabilityPolicy.BEST_EFFORT))
    publisher = server.create_publisher(CompressedImage, topic, qos)
    executor = MultiThreadedExecutor(num_threads=3, context=context)
    executor.add_node(server)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    node = TaskUiNode(context=context, parameter_overrides=[Parameter('image_topic', value=topic)])
    app = TaskUi(root, node)

    image = Image.new('RGB', (600, 300))
    image.paste((255, 0, 0), (0, 0, 200, 300))
    image.paste((0, 255, 0), (200, 0, 400, 300))
    image.paste((0, 0, 255), (400, 0, 600, 300))
    data = BytesIO()
    image.save(data, format='PNG')
    message = CompressedImage(format='rgb8; png compressed rgb8', data=data.getvalue())

    def wait(predicate, timeout=5, publish=None):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if publish is not None:
                publisher.publish(publish)
            root.update()
            if predicate():
                return
            time.sleep(.01)
        raise AssertionError(f'condition not reached: {app.preview.status.get()} / {app.controller.status}')

    try:
        root.update()
        assert app.notebook.select() == str(app.preview)
        assert 'Waiting' in app.preview.status.get() and app.preview._photo is None
        assert not server.calls and not app.controller.can_execute
        wait(lambda: publisher.get_subscription_count() == 1)
        wait(lambda: app.preview._photo is not None, publish=message)
        shown = ImageTk.getimage(app.preview._photo)
        assert shown.width == shown.height * 2
        for fraction, expected in [(1/6, (255, 0, 0)), (1/2, (0, 255, 0)), (5/6, (0, 0, 255))]:
            assert shown.getpixel((int(shown.width * fraction), shown.height // 2))[:3] == expected
        assert not server.calls and not app.controller.target

        root.geometry('900x680')
        root.update()
        wait(lambda: app.preview._frame.key[1] == (
            app.preview.canvas.winfo_width(), app.preview.canvas.winfo_height()))
        assert app.preview._photo.width() <= app.preview.canvas.winfo_width()
        assert app.preview._photo.height() <= app.preview.canvas.winfo_height()
        wait(lambda: 'STALE' in app.preview.status.get(), timeout=4)
        assert app.preview.canvas.itemcget(app.preview._notice, 'state') == 'normal'
        wait(lambda: 'Receiving' in app.preview.status.get(), publish=message)

        wait(lambda: namespace in app._targets)
        assert app.select_target(namespace) and app.connect_target()
        wait(lambda: app.controller.can_capture)
        malformed = CompressedImage(format='jpeg', data=b'not an image')
        wait(lambda: 'Image error' in app.preview.status.get(), publish=malformed)
        assert app.preview._photo is None
        assert app.controller.can_capture and not app.controller.uncertain
        server.replies['capture'] = (True, 'captured 1 test: (1, 2, 3)')
        app.buttons['capture'].invoke()
        wait(lambda: app.controller.can_execute, publish=message)
        wait(lambda: app.preview._photo is not None, publish=message)

        server.gates['execute'].clear()
        app.buttons['execute'].invoke()
        wait(lambda: 'execute' in server.calls, publish=message)
        heartbeat = []
        root.after(10, lambda: heartbeat.append(True))
        wait(lambda: bool(heartbeat), publish=message)
        app.buttons['cancel'].invoke()
        wait(lambda: 'cancel' in server.calls, publish=message)
        assert not app.controller.can_execute and not app.controller.can_change_target
        server.gates['execute'].set()
        wait(lambda: app.controller.can_acknowledge, publish=message)
        calls = list(server.calls)
        app.close()
        assert server.calls == calls
        assert not app.preview.decoder._thread.is_alive()
    finally:
        server.release_all()
        app.close()
        executor.shutdown(timeout_sec=3)
        thread.join(timeout=3)
        server.destroy_node()
        context.try_shutdown()

"""Opt-in real ROS+Tk tests. Use only isolated localhost domains and UUID mocks."""
import os
import threading
import time
import uuid
import pytest

pytestmark = pytest.mark.skipif(os.environ.get('FFW_TASK_UI_INTEGRATION') != '1', reason='explicit mock integration opt-in required')


def test_real_tk_trigger_lifecycle():
    assert os.environ.get('ROS_LOCALHOST_ONLY') == '1', 'localhost isolation required'
    assert 1 <= int(os.environ.get('ROS_DOMAIN_ID', '0')) <= 232, 'explicit non-default test domain required'
    rclpy = pytest.importorskip('rclpy')
    tk = pytest.importorskip('tkinter')
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.parameter import Parameter
    from ffw_task_ui.ros_adapter import TaskUiNode
    from ffw_task_ui.task_ui import TaskUi
    from support.mock_server import MockTaskServer
    try:
        root = tk.Tk()
    except tk.TclError:
        pytest.skip('working display required')
    context = Context()
    rclpy.init(context=context)
    namespace = '/task_ui_test_' + uuid.uuid4().hex + '/nested'
    server = MockTaskServer(namespace, context)
    other_namespace = namespace + '_other'
    other_server = MockTaskServer(other_namespace, context)
    executor = MultiThreadedExecutor(num_threads=3, context=context)
    executor.add_node(server)
    executor.add_node(other_server)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    node = TaskUiNode(context=context, parameter_overrides=[
        Parameter('image_topic', value=namespace + '/image/compressed')])
    app = TaskUi(root, node)
    state = app.controller

    def wait(predicate, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            root.update()
            if predicate():
                return
            time.sleep(.005)
        raise AssertionError('condition not reached: ' + state.status)

    try:
        root.update()
        assert not server.calls and not state.target and not state.can_capture
        wait(lambda: namespace in node.discover_targets())
        assert not server.calls and not state.target
        wait(lambda: namespace in app._targets)
        assert not server.calls and not state.target
        assert app.select_target(namespace)
        assert not server.calls and not state.target
        assert app.connect_target()
        wait(lambda: state.can_capture)
        wait(lambda: other_namespace in app._targets)
        assert app.select_target(other_namespace)
        assert app.connect_target()
        wait(lambda: state.can_capture)
        assert state.target == other_namespace and not state.capture_valid
        assert not server.calls and not other_server.calls
        assert app.select_target(namespace) and app.connect_target()
        wait(lambda: state.can_capture)
        assert all(name.startswith(namespace + '/') for name in node.resolved_names.values())
        app.namespace.set('/invalid name')
        app.apply_target()
        assert 'error' in state.status.lower() and state.target == namespace
        app.namespace.set(namespace)
        for message in ('captured 2 custom label: (1,2,3), yaw=4 deg; (5,6,7)', 'opaque success', ''):
            server.replies['capture'] = (True, message)
            app.buttons['capture'].invoke()
            wait(lambda: state.can_execute)
            app._last_discovery = float('-inf')
            app.refresh_targets()
            assert state.can_execute and state.target == namespace
            discover = node.discover_targets
            try:
                node.discover_targets = lambda: []
                app._last_discovery = float('-inf')
                app.refresh_targets()
                assert state.can_execute and state.target == namespace

                def graph_error():
                    raise RuntimeError('mock graph query failure')
                node.discover_targets = graph_error
                app._last_discovery = float('-inf')
                app.refresh_targets()
                assert state.can_execute and state.target == namespace
                assert 'unavailable' in app.discovery_status.get().lower()
            finally:
                node.discover_targets = discover
                app._last_discovery = float('-inf')
                app.refresh_targets()
            assert state.raw_capture == message
            assert app.raw_widget.get('1.0', 'end-1c') == message
            app.notebook.select(1)
            root.geometry('800x650')
            root.update()
            assert app.raw_widget.winfo_ismapped() and app.raw_widget.winfo_height() > 50
            app.buttons['execute'].invoke()
            app.buttons['execute'].invoke()
            wait(lambda: state.can_acknowledge)
            count = len(server.calls)
            app.ack_button.invoke()
            assert len(server.calls) == count and not state.can_execute
        assert server.calls.count('execute') == 3
        state.timeout_sec = .15
        server.gates['execute'].clear()
        app.buttons['capture'].invoke()
        wait(lambda: state.can_execute)
        app.buttons['execute'].invoke()
        wait(lambda: 'execute' in server.calls and bool(state.pending))
        app.buttons['cancel'].invoke()
        wait(lambda: 'cancel' not in state.pending)
        wait(lambda: state.pending['execute'].timed_out)
        assert not state.can_acknowledge and not state.can_change_target
        assert not app.select_target(namespace)
        assert not app.connect_target()
        assert str(app.target_dropdown['state']) == 'disabled'
        heartbeat = []
        root.after(10, lambda: heartbeat.append(True))
        wait(lambda: bool(heartbeat))
        server.gates['execute'].set()
        wait(lambda: state.can_acknowledge)
        assert not state.can_execute
        app.ack_button.invoke()
        assert state.can_capture and not state.can_execute
        app.namespace.set('')
        app.apply_target()
        assert not state.can_capture and not state.raw_capture and not state.logs
        count = len(server.calls)
        app.close()
        assert len(server.calls) == count
    finally:
        server.release_all()
        other_server.release_all()
        app.close()
        executor.shutdown(timeout_sec=3)
        thread.join(timeout=3)
        server.destroy_node()
        other_server.destroy_node()
        context.try_shutdown()

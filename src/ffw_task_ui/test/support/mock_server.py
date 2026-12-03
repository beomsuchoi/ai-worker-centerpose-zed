"""Test fixture only; no real backend imports or production entry point."""
import threading
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from std_srvs.srv import Trigger


class MockTaskServer(Node):
    def __init__(self, namespace, context):
        super().__init__('mock_task_server', namespace=namespace, context=context)
        self.calls = []
        self.replies = {k: (True, '') for k in ('capture', 'execute', 'cancel')}
        self.gates = {k: threading.Event() for k in self.replies}
        self.group = ReentrantCallbackGroup()
        for kind in self.replies:
            self.gates[kind].set()
            self.create_service(Trigger, kind, self.callback(kind), callback_group=self.group)

    def callback(self, kind):
        def respond(request, response):
            self.calls.append(kind)
            if not self.gates[kind].wait(15):
                response.success, response.message = False, 'test gate timed out'
            else:
                response.success, response.message = self.replies[kind]
            return response
        return respond

    def release_all(self):
        for gate in self.gates.values():
            gate.set()

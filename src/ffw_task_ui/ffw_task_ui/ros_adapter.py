"""ROS-only adapter: clients, no backend imports or motion commands."""
import math
import time
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.validate_full_topic_name import validate_full_topic_name
from sensor_msgs.msg import CompressedImage
from std_srvs.srv import Trigger
from .namespaces import discover_task_namespaces, normalize_namespace, service_names


class TriggerClient:
    def __init__(self, client):
        self.client = client

    def service_is_ready(self):
        return self.client.service_is_ready()

    def call_async(self):
        return self.client.call_async(Trigger.Request())


class TaskUiNode(Node):
    def __init__(self, **kwargs):
        super().__init__('task_ui', **kwargs)
        self.declare_parameter('target_namespace', '')
        self.declare_parameter('request_timeout_sec', 5.0)
        self.declare_parameter('image_topic', '/centerpose/image_axes/compressed')
        self.initial_target = self.get_parameter('target_namespace').value
        self.timeout_sec = self.get_parameter('request_timeout_sec').value
        if not math.isfinite(self.timeout_sec) or self.timeout_sec <= 0:
            raise ValueError('request_timeout_sec must be finite and positive')
        self.command_clients = {}
        self.resolved_names = {}
        self.target = ''
        # Only retain the newest compressed message. Decoding is outside ROS/Tk polling.
        self.latest_image = None
        self._image_revision = 0
        self.image_subscription = self.create_subscription(
            CompressedImage, self.get_parameter('image_topic').value, self._image_callback,
            QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                       reliability=ReliabilityPolicy.BEST_EFFORT,
                       durability=DurabilityPolicy.VOLATILE))
        self.image_topic = self.image_subscription.topic_name

    def _image_callback(self, message):
        self._image_revision += 1
        self.latest_image = (self._image_revision, message, time.monotonic())

    def discover_targets(self):
        """Read the ROS graph only. Discovery never sends a task command."""
        return discover_task_namespaces(self.get_service_names_and_types())

    def set_target(self, namespace):
        """Caller must ensure no pending request or unconfirmed motion exists."""
        namespace = normalize_namespace(namespace)
        names = service_names(namespace)
        for name in names.values():
            validate_full_topic_name(name, is_service=True)
        new = {}
        try:
            for kind, name in names.items():
                client = self.create_client(Trigger, name)
                new[kind] = TriggerClient(client)
                validate_full_topic_name(client.srv_name, is_service=True)
        except Exception:
            for wrapped in new.values():
                self.destroy_client(wrapped.client)
            raise
        for wrapped in self.command_clients.values():
            self.destroy_client(wrapped.client)
        self.command_clients = new
        self.resolved_names = {kind: wrapped.client.srv_name for kind, wrapped in new.items()}
        self.target = namespace
        return new

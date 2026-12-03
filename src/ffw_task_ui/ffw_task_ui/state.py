"""GUI-only command lifecycle; no ROS/Tk imports or robot completion inference."""
from collections import deque
from dataclasses import dataclass
from datetime import datetime
import math
import time


from .parser import parse_capture
from .namespaces import normalize_namespace


@dataclass
class Pending:
    future: object
    started: float
    generation: int
    timed_out: bool = False


class TaskController:
    """Adapters expose service_is_ready() and call_async() with no arguments.

    All methods run on the Tk thread. Futures are polled, never cancelled on
    timeout: a timed-out server request can still mutate backend state later.
    """

    def __init__(self, clients, timeout_sec=5.0, clock=time.monotonic):
        if not math.isfinite(timeout_sec) or timeout_sec <= 0:
            raise ValueError('timeout_sec must be finite and positive')
        self.target = ""
        self.capture_valid = False
        self.raw_capture = ""
        self.clients = clients
        self.timeout_sec = timeout_sec
        self.clock = clock
        self.pending = {}
        self.coordinates = ()
        self.logs = deque(maxlen=400)
        self.log_revision = 0
        self.available = {kind: False for kind in clients}
        self.generation = 0
        self.hold = False
        self.uncertain = False
        self.closed = False
        self.status = 'Waiting for services. No commands sent.'
        self.capture_request_time = '—'
        self.capture_response_time = '—'

    def log(self, message):
        self.log_revision += 1
        self.logs.append(f'{datetime.now().astimezone().isoformat(timespec="milliseconds")} {message}')

    def invalidate(self):
        self.generation += 1
        self.coordinates = ()
        self.capture_valid = False
        self.raw_capture = ""
        self.capture_request_time = self.capture_response_time = "—"

    def set_target(self, namespace, clients):
        if not self.can_change_target:
            raise RuntimeError("Cannot change tasks while requests or robot motion remain unconfirmed.")
        namespace = normalize_namespace(namespace)
        self.invalidate()
        self.target = namespace
        self.clients = clients
        self.available = {kind: False for kind in clients}
        self.raw_capture = ""
        self.capture_request_time = self.capture_response_time = "—"
        self.logs.clear()
        self.log_revision += 1
        self.status = "Waiting for services. No commands sent." if namespace else "Select a discovered task to connect."

    @property
    def can_change_target(self):
        return not (self.closed or self.pending or self.hold or self.uncertain)

    @property
    def can_capture(self):
        return (not self.closed and bool(self.target) and bool(self.clients) and all(self.available.values()) and not self.pending
                and not self.hold and not self.uncertain)

    @property
    def can_execute(self):
        return self.can_capture and self.capture_valid

    @property
    def can_cancel(self):
        return not self.closed and self.available.get('cancel', False) and 'cancel' not in self.pending

    @property
    def can_acknowledge(self):
        return not self.closed and self.hold and not self.pending and not self.uncertain

    def submit(self, kind):
        if kind not in self.clients:
            raise ValueError(f'unknown command: {kind}')
        if not getattr(self, f'can_{kind}'):
            self.log(f'{kind} blocked by GUI lifecycle')
            return False
        self.invalidate()
        if kind in ('execute', 'cancel'):
            self.hold = True
        if kind == 'capture':
            self.capture_request_time = datetime.now().astimezone().isoformat(timespec='milliseconds')
            self.capture_response_time = '—'
        self.log(f'REQUEST {kind} Trigger {{}}')
        try:
            future = self.clients[kind].call_async()
        except Exception as exc:
            # A transport exception does not establish that the server did not run.
            self.uncertain = self.hold = True
            self.status = 'Request error: outcome unknown. External recovery required.'
            self.log(f'ERROR {kind} submission: {exc!r}; external recovery required')
            return False
        self.pending[kind] = Pending(future, self.clock(), self.generation)
        self.status = f'Waiting for {kind} response. Robot completion is not verified.'
        return True

    def poll(self):
        if self.closed:
            return
        for kind, client in self.clients.items():
            try:
                ready = bool(client.service_is_ready())
            except Exception as exc:
                ready = False
                self.invalidate()
                self.uncertain = self.hold = True
                self.status = 'Service discovery error. External recovery required.'
                self.log(f'ERROR {kind} availability: {exc!r}; external recovery required')
            if ready != self.available[kind]:
                self.log(f'SERVICE {kind}: {"available" if ready else "unavailable"}')
                if not ready:
                    self.invalidate()
                    if self.pending:
                        self.hold = True
                    self.status = 'Service disconnected. Capture invalidated; capture again after reconnecting.'
                self.available[kind] = ready
        for kind, pending in list(self.pending.items()):
            # Deadline wins even if a future completed between GUI ticks.
            if not pending.timed_out and self.clock() - pending.started >= self.timeout_sec:
                pending.timed_out = True
                self.invalidate()
                self.hold = True
                self.status = 'Response timed out. Request remains unresolved; execution is locked.'
                self.log(f'TIMEOUT {kind}; future retained, controls locked')
            if not pending.future.done():
                continue
            del self.pending[kind]
            try:
                response = pending.future.result()
                success, message = response.success, response.message
                self.log(f'RESPONSE {kind} success={success!r} message={message!r}')
            except Exception as exc:
                self.invalidate()
                self.uncertain = self.hold = True
                self.status = 'Response error: server outcome unknown. External recovery required.'
                self.log(f'ERROR {kind} response: {exc!r}; external recovery required')
                continue
            if kind == 'capture':
                self.raw_capture = message
                self.capture_response_time = datetime.now().astimezone().isoformat(timespec='milliseconds')
                if pending.generation != self.generation or pending.timed_out or self.hold:
                    self.log('capture ignored: invalidated generation / recovery lock')
                    self.status = 'Late or invalidated capture received. Confirm robot idle before a new capture.'
                elif success is True:
                    self.capture_valid = True
                    try:
                        self.coordinates = parse_capture(message)
                        self.status = f'Capture accepted: {len(self.coordinates)} positions. Ready for your execution request.'
                    except (ValueError, TypeError) as exc:
                        self.coordinates = ()
                        self.status = 'Capture accepted. Coordinates unavailable; review the raw response before executing.'
                        self.log(f'PARSE ERROR {exc}')
                else:
                    self.invalidate()
                    self.raw_capture = message
                    self.capture_response_time = datetime.now().astimezone().isoformat(timespec='milliseconds')
                    self.status = 'Capture rejected. Previous capture cannot be used.'
            elif kind == 'execute':
                self.status = ('Pick & place request accepted. Robot completion is not verified.' if success is True
                               else 'Pick & place request rejected. Confirm robot idle before capturing again.')
            elif success is True and message == 'cancel requested':
                self.status = 'Cancel requested. Robot stop is not verified.'
            elif success is True and message == 'idle':
                self.status = 'Cancel response: idle. Robot stop is not verified.'
            elif success is True:
                self.status = 'Cancel response accepted. Confirm robot idle yourself.'
            else:
                self.status = 'Cancel rejected. Review the response log; robot stop is not verified.'

    def acknowledge(self):
        if not self.can_acknowledge:
            self.log('acknowledgement blocked: unresolved request / external recovery required')
            return False
        self.invalidate()
        self.hold = False
        self.status = 'Robot idle confirmed by operator only. Capture again for the next task.'
        self.log('USER ACKNOWLEDGEMENT ONLY; no robot command, no completion inference')
        return True

    def close(self):
        self.closed = True
        self.invalidate()
        self.log('GUI closed; no cancel/stop sent; pending requests may still run')

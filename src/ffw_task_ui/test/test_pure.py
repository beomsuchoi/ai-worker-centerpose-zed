from concurrent.futures import Future
from types import SimpleNamespace
import pytest

from ffw_task_ui.namespaces import normalize_namespace, service_names
from ffw_task_ui.parser import parse_capture
from ffw_task_ui.state import TaskController


class Client:
    def __init__(self):
        self.ready = True
        self.calls = []
        self.error = None

    def service_is_ready(self):
        return self.ready

    def call_async(self):
        if self.error:
            raise self.error
        future = Future()
        self.calls.append(future)
        return future


@pytest.fixture
def model():
    clients = {k: Client() for k in ('capture', 'execute', 'cancel')}
    now = [0.0]
    state = TaskController({}, clock=lambda: now[0])
    state.set_target('/test/nested', clients)
    state.poll()
    return state, clients, now


def respond(state, clients, kind, success=True, message=''):
    clients[kind].calls[-1].set_result(SimpleNamespace(success=success, message=message))
    state.poll()


@pytest.mark.parametrize('value,want', [('', ''), ('/', ''), (' ///a/b/// ', '/a/b'),
                                      ('centerpose_box', '/centerpose_box'), ('/arbitrary_2/x', '/arbitrary_2/x')])
def test_names(value, want):
    assert normalize_namespace(value) == want
    assert service_names(value) == ({k: want + '/' + k for k in ('capture', 'execute', 'cancel')} if want else {})


@pytest.mark.parametrize('value', ['/a//b', '/2bad', '/a b', '/한글', '/a-b', '/~', '/a/{b}', '/' + 'a'*260])
def test_invalid_names(value):
    with pytest.raises(ValueError):
        normalize_namespace(value)


def test_optional_parser():
    assert parse_capture('captured 2 arbitrary object(s): (1, -2.34, 3e-2), yaw=9.2 deg; (4, 5, 6), yaw=-2 deg') == (
        (1.0, -2.34, .03, 9.2), (4.0, 5.0, 6.0, -2.0))
    assert parse_capture('captured 1 label: (1, 2, 3)')[0][-1] is None


@pytest.mark.parametrize('text', ['', 'opaque', 'captured 2 x: (1, 2, 3)',
    'captured 1 x: (nan, 2, 3)', 'captured 1 x: (1e999, 2, 3)',
    'captured 1 x: (1, 2, 3), yaw=1e999 deg', 'captured 1 x: (1, 2, 3);',
    'captured 0 x: ', 'captured 1 x: (1, 2, 3) extra'])
def test_parser_rejects_partial(text):
    with pytest.raises(ValueError):
        parse_capture(text)


@pytest.mark.parametrize('text', ['', 'opaque success', 'captured 2 bad: (1,2,3)'])
def test_success_independent_of_parser(model, text):
    state, clients, _ = model
    assert state.submit('capture')
    respond(state, clients, 'capture', message=text)
    assert state.can_execute and state.capture_valid and not state.coordinates
    assert state.raw_capture == text
    assert state.submit('execute')
    assert not state.capture_valid and not state.submit('execute')
    respond(state, clients, 'execute', success=False, message='rejected')
    assert state.hold and state.can_acknowledge and not state.can_capture
    assert state.acknowledge() and state.can_capture and not state.can_execute
    assert len(clients['execute'].calls) == 1


def test_failure_disconnect_target_clear(model):
    state, clients, _ = model
    state.submit('capture')
    respond(state, clients, 'capture', message='captured 1 x: (1,2,3)')
    clients['capture'].ready = False
    state.poll()
    assert not state.capture_valid and not state.raw_capture and not state.coordinates
    clients['capture'].ready = True
    state.poll()
    assert not state.can_execute
    state.submit('capture')
    respond(state, clients, 'capture', False, 'old server queue still exists')
    assert not state.can_execute
    assert state.raw_capture == 'old server queue still exists'
    state.set_target('', {})
    assert not state.can_capture and not state.can_cancel
    assert state.raw_capture == '' and state.capture_response_time == '—'
    assert not state.logs


@pytest.mark.parametrize('kind', ['capture', 'execute', 'cancel'])
def test_timeout_retains_future_and_requires_ack(model, kind):
    state, clients, now = model
    if kind == 'execute':
        state.submit('capture'); respond(state, clients, 'capture')
    assert state.submit(kind)
    future = state.pending[kind].future
    now[0] = 6
    state.poll()
    assert state.pending[kind].future is future and not future.cancelled()
    assert not state.can_change_target and not state.acknowledge()
    assert not state.can_capture and not state.can_execute
    with pytest.raises(RuntimeError):
        state.set_target('/other', clients)
    respond(state, clients, kind)
    assert not state.can_execute and state.can_acknowledge
    assert state.acknowledge() and not state.can_execute


@pytest.mark.parametrize('kind', ['capture', 'execute'])
def test_cancel_pending_cannot_rearm(model, kind):
    state, clients, _ = model
    if kind == 'execute':
        state.submit('capture'); respond(state, clients, 'capture')
    state.submit(kind)
    assert state.submit('cancel') and not state.submit('cancel')
    respond(state, clients, 'cancel', message='arbitrary success')
    assert 'accepted' in state.status and not state.can_acknowledge
    respond(state, clients, kind, message='captured 1 x: (1,2,3)')
    assert not state.can_execute and state.can_acknowledge
    assert state.acknowledge() and not state.raw_capture


@pytest.mark.parametrize('phase', ['submit', 'response'])
def test_exception_uncertain(model, phase):
    state, clients, _ = model
    if phase == 'submit':
        clients['capture'].error = RuntimeError('transport')
        assert not state.submit('capture')
    else:
        state.submit('capture')
        clients['capture'].calls[-1].set_exception(RuntimeError('response'))
        state.poll()
    assert state.uncertain and not state.can_acknowledge and not state.can_change_target
    assert state.can_cancel


def test_close_never_calls_services(model):
    state, clients, _ = model
    state.close()
    assert all(not c.calls for c in clients.values())
    assert not state.can_capture and not state.can_cancel


def test_discovery_exception_locks_until_external_recovery(model):
    state, clients, _ = model
    def broken():
        raise RuntimeError('discovery unavailable')
    clients['capture'].service_is_ready = broken
    state.poll()
    assert state.uncertain and state.hold
    assert not state.can_change_target and not state.can_acknowledge


def test_disconnect_pending_capture_never_rearms(model):
    state, clients, _ = model
    state.submit('capture')
    clients['execute'].ready = False
    state.poll()
    clients['execute'].ready = True
    respond(state, clients, 'capture', message='captured 1 arbitrary: (1,2,3)')
    assert not state.capture_valid and state.can_acknowledge
    assert state.acknowledge() and not state.can_execute


def test_discovery_complete_typed_interfaces_only():
    from ffw_task_ui.namespaces import discover_task_namespaces
    trigger = ['std_srvs/srv/Trigger']
    services = [(f'{prefix}/{kind}', trigger) for prefix in ['/cell/custom_task', '/another']
                for kind in ('capture', 'execute', 'cancel')]
    services += [('/partial/capture', trigger), ('/partial/execute', trigger),
                 ('/partial/cancel', ['example/srv/Other']),
                 ('/mixed/capture', trigger + ['example/srv/Other']),
                 ('/mixed/execute', trigger), ('/mixed/cancel', trigger),
                 ('/capture', trigger), ('/bad//capture', trigger)]
    assert discover_task_namespaces(services) == ['/another', '/cell/custom_task']
    assert discover_task_namespaces([]) == []

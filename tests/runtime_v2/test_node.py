"""The chassis node of Dora Nav's integration graph (tests/runtime_v2/node.py), against the node contract of Dora Nav's
tests/runtime_v2/README.md "Package robots" (DORA_NAV-private#11, 5b4d81db). Ported from agilex-hunter-dora-node
61dfbc7 (tests/runtime_v2/test_node.py). Simulation only: sockets and the CAN opener are forbidden (test_plant's
autouse fixture), and every Dora node here is a test double."""
import json
import subprocess
import sys
import types
from collections import deque
from pathlib import Path

import pytest

from ..test_execution_runtime import Clock, digest
from .node import NodeProxy, observe_runtime, run_fixture
from .test_plant import no_devices, plant_config, runtime_config  # noqa: F401 (no_devices is autouse)

ROOT = Path(__file__).resolve().parents[2]


class Raw(bytes):
    dtype = 'uint8'


class Value:
    """A Dora input value: what to_numpy gives the runtime."""
    def __init__(self, wire):
        self.wire = Raw(wire)

    def to_numpy(self, zero_copy_only=False):
        return self.wire


def no_arrow(monkeypatch):
    """The node encodes outputs with numpy/pyarrow; these stand-ins hand the test the bytes."""
    monkeypatch.setitem(sys.modules, 'numpy', types.SimpleNamespace(frombuffer=lambda b, dtype: b, uint8='uint8'))
    monkeypatch.setitem(sys.modules, 'pyarrow', types.SimpleNamespace(array=lambda b: b))


def wrapper(tmp_path, **changes):
    cfg = dict(execution=runtime_config(), plant=plant_config(), trace_path=str(tmp_path / 'events.jsonl'),
               fault_trigger=str(tmp_path / 'driver-fault.trigger'), trace_limit_bytes=1 << 20)
    cfg.update(changes)
    path = tmp_path / 'wrapper.json'
    path.write_text(json.dumps(cfg))
    faults = tmp_path / 'faults.json'
    faults.write_text('{}')
    return path, faults


def test_shared_node_and_fence_drop_preserve_bytes():
    clock = Clock()
    records, sent = [], []
    fence = b'{"kind":"revoke", "request":{"operation_id":"drop"}}'
    old = b'{"kind":"revoke", "request":{"operation_id":"delay"},"original":7}'

    class Node:
        def __iter__(self):
            yield dict(type='INPUT', id='cmd_vel', value=Value(fence))
            yield dict(type='INPUT', id='cmd_vel', value=Value(old))
            clock.now = 20
            yield dict(type='INPUT', id='tick')

        def send_output(self, port, value):
            sent.append((port, value))
    proxy = NodeProxy(Node(), dict(drop_fence_operation='drop', delay_fence_operation='delay', delay_fence_ns=10,
                                   drop_ack_operation='ack'), records.append, clock=clock)
    events = list(proxy)
    assert len(events) == 2 and events[0]['value'].wire == old and events[1]['id'] == 'tick'
    ack = Value(b'{"kind":"feedback","authorization":{"last_fence":{"request":{"operation_id":"ack"}}}}')
    proxy.send_output('state', ack)
    proxy.send_output('state', ack)
    assert sent == [('state', ack)]
    assert sum(e['kind'] == 'intentional_drop' for e in records) == 2


@pytest.mark.parametrize('faults', [dict(drop_everything='x'), dict(delay_fence_operation='op'),
                                    dict(delay_fence_operation='op', delay_fence_ns=0), []])
def test_only_the_contract_faults_are_accepted(faults):
    with pytest.raises(ValueError):
        NodeProxy(iter([]), faults, lambda e: None, clock=Clock())


def test_fixture_shares_one_node_with_truth_emitter(tmp_path, monkeypatch):
    cfg = runtime_config()
    local = cfg['source_binding']
    clock, output, count = Clock(), [], []
    base = dict(protocol='source.binding/v1', graph_id='nav', boot_id='boot', manifest_sha256=digest(local['manifest']),
                challenge_id='challenge')
    events = deque([dict(type='INPUT', id='source_control',
                         value=Value(json.dumps(dict(base, kind='challenge', deadline_ns='1000')).encode()))])

    class Node:
        def __init__(self):
            count.append(True)

        def __iter__(self):
            while events:
                e = events.popleft()
                if e['type'] == 'INPUT' and e['id'] == 'tick':
                    clock.now += 10_000_000
                yield e

        def send_output(self, port, value):
            m = json.loads(bytes(value))
            output.append((port, m))
            if port == 'source_reply':
                if m['kind'] == 'hello':
                    i = m['source_instance']
                    roster = dict(chassis=i, system=i, linear_motion=i, nav='nav', gate='gate', yaw_motion='imu')
                    response = dict(base, kind='install', roster=roster, roster_sha256=digest(roster))
                elif m['kind'] == 'installed':
                    response = dict(base, kind='activate', roster_sha256=m['roster_sha256'])
                else:
                    events.append(dict(type='INPUT', id='tick'))
                    events.append(dict(type='STOP'))
                    return
                events.append(dict(type='INPUT', id='source_control', value=Value(json.dumps(response).encode())))
    no_arrow(monkeypatch)
    path = tmp_path / 'fixture.json'
    path.write_text(json.dumps(dict(execution=cfg, plant=plant_config())))
    fault = tmp_path / 'fault.json'
    fault.write_text('{}')
    assert run_fixture(path, fault, node_factory=Node, clock=clock, record=lambda e: None) == 0
    assert count == [True] and any(p == 'plant_truth' and m['simulated'] for p, m in output)
    assert not any(p == 'state' and m.get('armed') for p, m in output)


@pytest.mark.parametrize('which', ['authority', 'plant'])
def test_the_node_refuses_to_start_unless_both_are_simulated(tmp_path, which):
    path, faults = wrapper(tmp_path)
    cfg = json.loads(path.read_text())
    (cfg['execution']['authority'] if which == 'authority' else cfg['plant'])['simulated'] = False
    path.write_text(json.dumps(cfg))
    with pytest.raises(ValueError, match='simulation fixture required'):
        run_fixture(path, faults, node_factory=lambda: pytest.fail('must refuse before the node'), clock=Clock())


def test_file_trigger_drops_next_retire_only(tmp_path):
    trigger = tmp_path / 'fault.trigger'
    trigger.write_text(json.dumps(dict(action='drop_fence')))
    clock, records = Clock(), []
    initial = Value(b'{"kind":"revoke","request":{"operation_id":"startup"}}')
    retirement = Value(b'{"kind":"retire","request":{"operation_id":"task-stop"}}')
    events = [dict(type='INPUT', id='cmd_vel', value=v) for v in (initial, retirement, retirement)]
    proxy = NodeProxy(iter(events), {}, records.append, clock=clock, trigger_path=trigger)
    assert [e['value'] for e in proxy] == [initial, retirement]
    drops = [e for e in records if e['kind'] == 'intentional_drop']
    assert len(drops) == 1 and bytes.fromhex(drops[0]['wire_hex']) == retirement.wire


def test_a_trigger_written_after_the_startup_revoke_drops_the_next_retire(tmp_path):
    """Dora Nav's runner writes the trigger mid-task, after the startup revoke, then cancels: the node reads the file at
    the first revoke or retire after it appears, not only at the first revoke or retire it sees."""
    trigger = tmp_path / 'fault.trigger'
    clock, records = Clock(), []
    initial = Value(b'{"kind":"revoke","request":{"operation_id":"startup"}}')
    retirement = Value(b'{"kind":"retire","request":{"operation_id":"task-stop"}}')

    def events():
        yield dict(type='INPUT', id='cmd_vel', value=initial)
        trigger.write_text(json.dumps(dict(action='drop_fence')))
        yield dict(type='INPUT', id='cmd_vel', value=retirement)
        yield dict(type='INPUT', id='cmd_vel', value=retirement)
    proxy = NodeProxy(events(), {}, records.append, clock=clock, trigger_path=trigger)
    assert [e['value'] for e in proxy] == [initial, retirement]
    (drop,) = [e for e in records if e['kind'] == 'intentional_drop']
    assert bytes.fromhex(drop['wire_hex']) == retirement.wire


def test_file_trigger_drops_the_ack_of_the_next_retire_once(tmp_path):
    trigger = tmp_path / 'fault.trigger'
    trigger.write_text(json.dumps(dict(action='drop_ack')))
    clock, records, sent = Clock(), [], []
    retirement = Value(b'{"kind":"retire","request":{"operation_id":"task-stop"}}')

    class Node:
        def __iter__(self):
            yield dict(type='INPUT', id='cmd_vel', value=retirement)

        def send_output(self, port, value):
            sent.append((port, value))
    proxy = NodeProxy(Node(), {}, records.append, clock=clock, trigger_path=trigger)
    assert [e['value'] for e in proxy] == [retirement]          # the retire itself goes through
    ack = Value(b'{"kind":"feedback","authorization":{"last_fence":{"request":{"operation_id":"task-stop"}}}}')
    other = Value(b'{"kind":"feedback","authorization":{"last_fence":{"request":{"operation_id":"startup"}}}}')
    for value in (other, ack, ack):
        proxy.send_output('state', value)
    assert sent == [('state', other), ('state', ack)]
    (drop,) = [e for e in records if e['kind'] == 'intentional_drop']
    assert drop['port'] == 'state' and bytes.fromhex(drop['wire_hex']) == ack.wire


@pytest.mark.parametrize('text', ['{"action":"drop_everything"}', '{"action":"drop_fence","extra":1}'])
def test_a_trigger_outside_the_contract_stops_the_node(tmp_path, text):
    trigger = tmp_path / 'fault.trigger'
    trigger.write_text(text)
    events = [dict(type='INPUT', id='cmd_vel', value=Value(b'{"kind":"retire","request":{"operation_id":"x"}}'))]
    with pytest.raises(ValueError, match='invalid test trigger'):
        list(NodeProxy(iter(events), {}, lambda e: None, clock=Clock(), trigger_path=trigger))


def test_runtime_observer_records_actual_authority_expiry_and_restores_class():
    from tracer_mini_node.execution import runtime as module
    original, clock, records = module.DriverAuthority, Clock(), []
    with observe_runtime(clock, records.append):
        assert issubclass(module.DriverAuthority, original)
        cfg = runtime_config()['authority']
        cfg['boot_id'] = 'boot'
        authority = module.DriverAuthority(cfg, 'instance', clock.monotonic_ns)
        authority._state = 'armed'
        clock.now = 2
        authority.tick(clock.now)
        assert authority.authorization()['state'] == 'disarmed'
    assert module.DriverAuthority is original
    assert any(e.get('mechanism') == 'health_deadline' for e in records)


def test_runtime_observer_records_late_motion_after_the_real_handling():
    from tracer_mini_node.execution import runtime as module
    clock, records = Clock(), []
    m = dict(cmd_seq='7', task_id='t', backend_goal_id='g', issued_at_ns='10', valid_until_ns='40')
    with observe_runtime(clock, records.append):
        cfg = runtime_config()['authority']
        cfg['boot_id'] = 'boot'
        authority = module.DriverAuthority(cfg, 'instance', clock.monotonic_ns)
        authority._active = dict(m)
        authority._late_motion(m, 55)
        assert authority._active is None
    (event,) = [e for e in records if e['kind'] == 'late_command']
    assert event == dict(kind='late_command', at_ns=55, cmd_seq='7', task_id='t', backend_goal_id='g',
                         issued_at_ns='10', valid_until_ns='40', late_ns=15, age_ns=45)


@pytest.mark.parametrize('limit', [0, 256 * 1024 * 1024 + 1, 1.5, '1'])
def test_trace_capacity_is_explicit_and_bounded(tmp_path, limit):
    path, faults = wrapper(tmp_path, trace_limit_bytes=limit)
    with pytest.raises(ValueError, match='trace capacity'):
        run_fixture(path, faults, node_factory=lambda: pytest.fail('must reject before node'), clock=Clock())


def test_a_full_trace_ends_with_one_incomplete_line(tmp_path, monkeypatch):
    path, faults = wrapper(tmp_path, trace_limit_bytes=200)
    events = [dict(type='INIT')] * 5 + [dict(type='STOP')]
    no_arrow(monkeypatch)

    class Node:
        def __iter__(self):
            return iter(events)

        def send_output(self, port, value):
            pass
    assert run_fixture(path, faults, node_factory=Node, clock=Clock()) == 0
    lines = [json.loads(line) for line in (tmp_path / 'events.jsonl').read_text().splitlines()]
    assert lines[-1] == dict(kind='trace_incomplete', reason='capacity')
    assert sum(line['kind'] == 'trace_incomplete' for line in lines) == 1 and len(lines) < 6
    assert sum(len(json.dumps(line)) + 1 for line in lines[:-1]) <= 200


def test_the_trace_file_is_created_exclusively(tmp_path):
    path, faults = wrapper(tmp_path)
    (tmp_path / 'events.jsonl').write_text('')
    with pytest.raises(FileExistsError):
        run_fixture(path, faults, node_factory=lambda: pytest.fail('must not start'), clock=Clock())


def test_the_module_entry_runs_the_fixture_from_its_arguments(tmp_path):
    """`python -m tests.runtime_v2.node --config --faults`, as the graph's chassis node is launched; a fixture that is
    not simulated is refused before any Dora import."""
    path, faults = wrapper(tmp_path)
    cfg = json.loads(path.read_text())
    cfg['plant']['simulated'] = False
    path.write_text(json.dumps(cfg))
    run = subprocess.run([sys.executable, '-m', 'tests.runtime_v2.node', '--config', str(path), '--faults', str(faults)],
                         cwd=ROOT, capture_output=True, text=True, timeout=60)
    assert run.returncode != 0 and 'simulation fixture required' in run.stderr
    missing = subprocess.run([sys.executable, '-m', 'tests.runtime_v2.node', '--config', str(path)], cwd=ROOT,
                             capture_output=True, text=True, timeout=60)
    assert missing.returncode == 2 and '--faults' in missing.stderr


# The node end to end: NavDouble plays the rest of the graph (navcmd, cmd_gate, the Mid-360's IMU, the timer).

def drive(tmp_path, monkeypatch, *, goal=(1., 0., 0.), trigger=None):
    """run_fixture on the package's config with NavDouble driving the plant from its start pose (0, 0, 0) to goal;
    with trigger, NavDouble writes the driver fault trigger mid-task, just before the retire (after the startup revoke),
    as Dora Nav's runner does. Returns the double and the node's trace events."""
    from .nav_double import NavDouble
    path, faults = wrapper(tmp_path, trace_limit_bytes=64 * 1024 * 1024)    # about 5 MB per run
    cfg = json.loads(path.read_text())
    clock = Clock()
    nav = NavDouble(cfg['execution'], clock, goal=goal, trigger=trigger and (cfg['fault_trigger'], trigger))
    no_arrow(monkeypatch)
    assert run_fixture(path, faults, node_factory=lambda: nav, clock=clock) == 0
    assert Path(cfg['fault_trigger']).is_file() == bool(trigger)
    return nav, [json.loads(line) for line in Path(cfg['trace_path']).read_text().splitlines()]


def test_the_node_runs_a_full_cycle_on_the_plant(tmp_path, monkeypatch):
    """Bind, arm (CAN mode confirmed on a later 0x211), drive to the goal, retire (zero, still armed), stop evidence
    from every role after the retire, revoke (disarmed). Every nonzero 0x111 the plant took had a motion permit."""
    from .nav_double import check_trace
    nav, trace = drive(tmp_path, monkeypatch)
    assert nav.phase == 'done' and nav.armed_at < nav.retired_at < nav.evidence_at <= nav.revoked_at
    assert nav.distance_to_goal() < .05
    check_trace(trace)
    sends = [e for e in trace if e['kind'] == 'send' and e['can_id'] == 0x111]
    assert any(e['permit']['kind'] == 'motion' for e in sends)
    assert not [e for e in sends if e['at_ns'] >= nav.retired_at and e['permit']['kind'] == 'motion'], 'moved after retire'
    (transition,) = [e for e in trace if e['kind'] == 'authority_transition']
    assert (transition['previous'], transition['current'], transition['reason']) == ('armed', 'disarmed', 'revoke')
    assert transition['at_ns'] == nav.revoked_at
    assert nav.feedback[-1]['armed'] is False


def test_a_dropped_retire_still_stops_the_plant_when_its_permit_runs_out(tmp_path, monkeypatch):
    """drop_fence: the retire never reaches the driver (its fence is not applied), so the last motion command runs
    only until its own valid_until; the plant then takes a zero frame and the stop evidence still comes."""
    from .nav_double import check_trace
    nav, trace = drive(tmp_path, monkeypatch, trigger='drop_fence')
    (drop,) = [e for e in trace if e['kind'] == 'intentional_drop']
    dropped = json.loads(bytes.fromhex(drop['wire_hex']))
    assert drop['port'] == 'cmd_vel' and dropped['kind'] == 'retire' and drop['at_ns'] == nav.retired_at
    after = [f for f in nav.feedback if f['at_ns'] > nav.retired_at and f['at_ns'] < nav.revoked_at]
    assert after and all(f['authorization']['applied_fence_seq'] == '1' for f in after), 'the retire was never applied'
    moves = [e for e in trace if e['kind'] == 'send' and e['can_id'] == 0x111 and e['permit']['kind'] == 'motion']
    last_valid = max(int(e['permit']['message']['valid_until_ns']) for e in moves)
    assert last_valid > nav.retired_at
    zero = [e for e in trace if e['kind'] == 'send' and e['permit']['kind'] == 'zero' and e['at_ns'] > nav.retired_at]
    assert zero and zero[0]['at_ns'] <= last_valid, 'a zero frame at the permit expiry'
    assert nav.evidence_at is not None and nav.phase == 'done'
    check_trace(trace)


def test_a_dropped_retire_ack_comes_on_the_next_feedback(tmp_path, monkeypatch):
    """drop_ack: the retire is applied (the plant stops at once) but the first feedback acknowledging it is dropped;
    the next feedback still carries the acknowledgement."""
    from .nav_double import check_trace
    nav, trace = drive(tmp_path, monkeypatch, trigger='drop_ack')
    (drop,) = [e for e in trace if e['kind'] == 'intentional_drop']
    dropped = json.loads(bytes.fromhex(drop['wire_hex']))
    operation = dropped['authorization']['last_fence']['request']['operation_id']
    assert drop['port'] == 'state' and operation == nav.retire_operation
    acked = [f for f in nav.feedback if (f['authorization']['last_fence'] or {}).get('request', {}).get('operation_id') == operation]
    assert acked and acked[0]['at_ns'] > drop['at_ns'], 'the acknowledgement arrives on a later feedback'
    moves = [e for e in trace if e['kind'] == 'send' and e['permit']['kind'] == 'motion' and e['at_ns'] >= nav.retired_at]
    assert moves == [] and nav.phase == 'done'
    check_trace(trace)

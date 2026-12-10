"""The chassis node of Dora Nav's offline integration graph: one shared Dora node wraps the unchanged Tracer Mini /2
runtime (tracer_mini_node.execution.runtime.run_node) on the differential plant (plant.py). Faults only drop or delay
bytes.

Dora Nav's graph (tests/runtime_v2/graph.py, prepare_graph(..., robot=TRACER_MINI), DORA_NAV-private#11 5b4d81db)
launches it as `<DORA_NODE_PYTHON> -m tests.runtime_v2.node --config gen/chassis-wrapper.json --faults
gen/chassis-faults.json` with PYTHONPATH=<this package>; the contract is Dora Nav's tests/runtime_v2/README.md
"Package robots". From agilex-hunter-dora-node 61dfbc7 (tests/runtime_v2/node.py), without its P4B CPU-split
diagnostics (cpu_split.json), which no contract or acceptance check reads. Simulation only: it refuses to start unless
the authority and the plant are both simulated, and it opens no CAN device or socket."""
from copy import deepcopy
from contextlib import contextmanager
import argparse
import json
from pathlib import Path
import threading
import time
from tracer_mini_node.execution.runtime import run_node
from .plant import PlantTransport

FAULTS = {'drop_fence_operation', 'delay_fence_operation', 'delay_fence_ns', 'drop_ack_operation'}
TRIGGERS = ('drop_fence', 'drop_ack')


def wire(value):
    if isinstance(value, (bytes, bytearray)):
        return bytes(value)
    return bytes(value.to_numpy(zero_copy_only=False))


class NodeProxy:
    """The Dora node the runtime sees: records every event, applies the test faults (drop or delay one retire, drop
    the feedback that acknowledges one), and keeps the shared Dora context on its owner thread."""
    def __init__(self, node, faults, record, *, clock, trigger_path=None):
        if not isinstance(faults, dict) or set(faults) - FAULTS:
            raise ValueError('unsupported test fault')
        if 'delay_fence_operation' in faults and (type(faults.get('delay_fence_ns')) is not int or faults['delay_fence_ns'] <= 0):
            raise ValueError('bounded positive delay required')
        self.node, self.faults, self.clock, self.record = node, deepcopy(faults), clock, record
        self.trigger_path = Path(trigger_path) if trigger_path else None
        self.trigger_loaded, self.trigger_action = False, None
        self.used, self.delayed, self.owner = set(), [], threading.get_ident()

    def _owner(self):
        if threading.get_ident() != self.owner:
            raise RuntimeError('shared Dora context must stay on owner thread')

    def __iter__(self):
        for event in self.node:
            self._owner()
            now = self.clock.monotonic_ns()
            if event['type'] != 'INPUT':
                self.record(dict(kind='lifecycle', event_type=event['type'], at_ns=now))
            ready = [p for p in self.delayed if p[0] <= now]
            self.delayed = [p for p in self.delayed if p[0] > now]
            for _, old in ready:
                self.record(dict(kind='deliver_delayed', at_ns=now, port=old['id'], wire_hex=wire(old['value']).hex()))
                yield old
            if event['type'] == 'INPUT' and event['id'] != 'tick':
                raw = wire(event['value'])
                self.record(dict(kind='receive', at_ns=now, port=event['id'], wire_hex=raw.hex()))
                try:
                    m = json.loads(raw)
                except (ValueError, TypeError):
                    m = {}
                if event['id'] == 'cmd_vel' and isinstance(m, dict) and m.get('kind') in ('revoke', 'retire'):
                    operation = (m.get('request') or {}).get('operation_id')
                    self._load_trigger()
                    if self.trigger_action and m['kind'] == 'retire':
                        # The first retire after the trigger arms its action for that retire's operation.
                        self.faults[self.trigger_action + '_operation'] = operation
                        self.trigger_action = None
                    for action in ('drop_fence', 'delay_fence'):
                        if action not in self.used and operation is not None and operation == self.faults.get(action + '_operation'):
                            self.used.add(action)
                            if action == 'delay_fence':
                                self.delayed.append((now + self.faults['delay_fence_ns'], event))
                            self.record(dict(kind='intentional_drop' if action == 'drop_fence' else 'intentional_delay',
                                             at_ns=now, port=event['id'], wire_hex=raw.hex()))
                            break
                    else:
                        yield event
                    continue
            yield event

    def _load_trigger(self):
        """The fault trigger file is read once, when the first revoke or retire arrives after it appears."""
        if self.trigger_path and not self.trigger_loaded and self.trigger_path.is_file():
            trigger = json.loads(self.trigger_path.read_text())
            if not isinstance(trigger, dict) or set(trigger) != {'action'} or trigger['action'] not in TRIGGERS:
                raise ValueError('invalid test trigger')
            self.trigger_action, self.trigger_loaded = trigger['action'], True

    def send_output(self, port, value):
        self._owner()
        raw = wire(value)
        now = self.clock.monotonic_ns()
        try:
            m = json.loads(raw)
        except (ValueError, TypeError):
            m = {}
        if port == 'state' and isinstance(m, dict) and m.get('kind') == 'feedback':
            operation = ((m.get('authorization') or {}).get('last_fence') or {}).get('request', {}).get('operation_id')
            if 'drop_ack' not in self.used and operation is not None and operation == self.faults.get('drop_ack_operation'):
                self.used.add('drop_ack')
                self.record(dict(kind='intentional_drop', at_ns=now, port=port, wire_hex=raw.hex()))
                return
        self.node.send_output(port, value)
        self.record(dict(kind='output', at_ns=now, port=port, wire_hex=raw.hex()))


@contextmanager
def observe_runtime(clock, record):
    """Test process only: run the original authority transition, then record it (and every late motion command)."""
    from tracer_mini_node.execution import runtime as module
    original = module.DriverAuthority

    class ObservedAuthority(original):
        def _stop(self, reason):
            previous, now = self._state, clock.monotonic_ns()
            expired = now >= self._health_until
            super()._stop(reason)
            if previous != self._state:
                record(dict(kind='authority_transition', at_ns=now, previous=previous, current=self._state, reason=reason,
                            mechanism='health_deadline' if reason == 'authority_expired' and expired else reason))

        def _late_motion(self, m, now):
            super()._late_motion(m, now)
            issued, until = int(m['issued_at_ns']), int(m['valid_until_ns'])
            record(dict(kind='late_command', at_ns=now, cmd_seq=m['cmd_seq'], task_id=m['task_id'],
                        backend_goal_id=m['backend_goal_id'], issued_at_ns=m['issued_at_ns'],
                        valid_until_ns=m['valid_until_ns'], late_ns=now - until, age_ns=now - issued))
    module.DriverAuthority = ObservedAuthority
    try:
        yield
    finally:
        module.DriverAuthority = original


class HostClock:
    def __init__(self):
        self.boot_id = Path('/proc/sys/kernel/random/boot_id').read_text().strip()
    monotonic_ns = staticmethod(time.monotonic_ns)


def run_fixture(config_path, fault_path, *, node_factory=None, clock=None, record=None):
    """Run the unchanged production runtime with the wrapper's `execution` config on the plant. node_factory is
    dora.Node by default; offline tests pass their own node_factory, clock (monotonic_ns() and boot_id) and record."""
    config = json.loads(Path(config_path).read_text())
    faults = json.loads(Path(fault_path).read_text())
    if config['execution']['authority']['simulated'] is not True or config['plant']['simulated'] is not True:
        raise ValueError('simulation fixture required')
    limit = config.get('trace_limit_bytes', 16 * 1024 * 1024)
    if type(limit) is not int or not 0 < limit <= 256 * 1024 * 1024:
        raise ValueError('trace capacity must be 1..256MiB')
    clock = clock or HostClock()
    stream = None
    if record is None:
        stream = Path(config['trace_path']).open('x')
        used, overflow = [0], [False]

        def record(event):
            if overflow[0]:
                return
            line = json.dumps(event, allow_nan=False) + '\n'
            used[0] += len(line.encode())
            if used[0] > limit:
                stream.write('{"kind":"trace_incomplete","reason":"capacity"}\n')
                stream.flush()
                overflow[0] = True
                return
            stream.write(line)
            stream.flush()
    try:
        if node_factory is None:
            from dora import Node
            node_factory = Node
        import numpy as np
        import pyarrow as pa
        proxy = NodeProxy(node_factory(), faults, record, clock=clock, trigger_path=config.get('fault_trigger'))

        def transport(c, mapper):
            def truth(value):
                proxy.send_output('plant_truth', pa.array(np.frombuffer(json.dumps(value, allow_nan=False).encode(), np.uint8)))
            return PlantTransport(c, mapper, config['plant'], truth, record)
        with observe_runtime(clock, record):
            return run_node(config['execution'], node_factory=lambda: proxy, transport_factory=transport, clock=clock)
    finally:
        if stream:
            stream.close()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', required=True)
    parser.add_argument('--faults', required=True)
    args = parser.parse_args()
    raise SystemExit(run_fixture(args.config, args.faults))

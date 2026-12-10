"""An in-process stand-in for the rest of Dora Nav's integration graph around the chassis node (node.py): the Dora node
run_fixture's runtime reads from and writes to. It plays
- navcmd: the source binding (challenge, install, activate), discovery, bind_disarmed, the fences (a startup revoke,
  the task's retire, the final revoke), health pulses and prepare_arm with the rearm budgets;
- cmd_gate: one motion command every 20 ms toward a goal pose (turn in place, drive, turn to the goal heading: a
  differential base), each valid for 100 ms;
- the IMU (the Mid-360's livox_imu on the Tracer): one sample per plant_truth sample, the truth's yaw rate;
- the timer: a tick every 10 ms of the test clock;
- the runtime runner's driver faults (trigger=(path, action)): the fault trigger file written mid-task, after the
  startup revoke and just before the task's retire, as Dora Nav's runner writes it before it cancels.

Its roster and binding come from the wrapper's `execution` (the source-binding manifest, the authority's identity and
yaw_motion source) and from the driver's own hello, so the package's test config and Dora Nav's generated
chassis-wrapper.json both run. Simulation only: no Dora, no socket, no CAN."""
from collections import deque
import hashlib
import json
import math
from pathlib import Path

MS = 1_000_000
TICK_NS = 10 * MS
COMMAND_PERIOD_NS = 20 * MS
COMMAND_VALID_NS = 100 * MS
HEALTH_PERIOD_NS = 500 * MS
HEALTH_VALID_NS = 1000 * MS
SETTLE_LIMIT_NS = 2000 * MS
BUDGETS_NS = dict(driver=500 * MS, gate=750 * MS, relay=1000 * MS, provider=1250 * MS)   # tracer-mini-v1's rearm budgets
GRAPH_ID = 'nav-graph'
MOTION_FIELDS = ('valid_until_ns', 'hard_deadline_ns', 'task_id', 'backend_goal_id', 'control_epoch', 'fence_seq')
SEND_FIELDS = {'at_ns', 'can_id', 'data_hex', 'permit', 'generation', 'ticket'}
TRUTH_FIELDS = {'schema', 'run_id', 'boot_id', 'seq', 'source_timestamp', 'simulated', 'valid', 'reason', 'pose', 'v',
                'yaw_rate'}


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'), ensure_ascii=False).encode()).hexdigest()


def wire(value):
    return bytes(value) if isinstance(value, (bytes, bytearray)) else bytes(value.to_numpy(zero_copy_only=False))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Raw(bytes):
    dtype = 'uint8'


class Value:
    """A Dora input value (what run_node reads with to_numpy)."""
    def __init__(self, payload):
        self.wire = Raw(json.dumps(payload).encode())

    def to_numpy(self, zero_copy_only=False):
        return self.wire


class NavDouble:
    def __init__(self, execution, clock, *, goal, max_ns=60_000 * MS, speed=.15, position_tolerance=.03,
                 yaw_tolerance=.02, trigger=None):
        self.execution, self.clock, self.goal, self.trigger = execution, clock, tuple(goal), trigger
        authority = execution['authority']
        self.robot_id, self.resource, self.simulated = authority['robot_id'], authority['resource'], authority['simulated']
        self.speed = min(speed, authority['max_v'])
        self.max_w = .8 * authority['max_angular']
        self.position_tolerance, self.yaw_tolerance, self.max_ns = position_tolerance, yaw_tolerance, max_ns
        self.binding_config = execution['source_binding']
        self.manifest = self.binding_config['manifest']
        self.queue = deque()
        self.phase = 'handshake'
        self.feedback, self.truth = [], []
        self.binding = self.roster = None
        self.health_seq = self.imu_seq = self.cmd_seq = 0
        self.next_health = self.next_command = None
        self.armed_at = self.retired_at = self.evidence_at = self.revoked_at = None
        self.retire_operation = 'retire-task'
        self.base = dict(protocol='source.binding/v1', graph_id=GRAPH_ID, boot_id=clock.boot_id,
                         manifest_sha256=digest(self.manifest), challenge_id='challenge')
        deadline = clock.monotonic_ns() + int(self.manifest['timeout_ns'])
        self._input('source_control', dict(self.base, kind='challenge', deadline_ns=str(deadline)))

    # The Dora node API run_node uses.
    def __iter__(self):
        while True:
            while self.queue:
                yield self.queue.popleft()
            if self.phase == 'done' or self.clock.monotonic_ns() >= self.max_ns:
                yield dict(type='STOP')
                return
            self.clock.now += TICK_NS
            self._act(self.clock.monotonic_ns())
            yield dict(type='INPUT', id='tick')

    def send_output(self, port, value):
        m = json.loads(wire(value))
        now = self.clock.monotonic_ns()
        if port == 'source_reply':
            self._source_reply(m)
        elif port == 'plant_truth':
            self.truth.append(m)
            self._imu(m)
        elif port == 'state':
            self._state(m, now)

    # navcmd
    def _input(self, port, payload):
        self.queue.append(dict(type='INPUT', id=port, value=Value(payload)))

    def _message(self, kind, **kw):
        return dict(v=2, kind=kind, binding=self.binding, simulated=self.simulated, **kw)

    def _source_reply(self, m):
        if m['kind'] == 'hello':
            driver = m['source_instance']
            roster = {}
            for node, n in self.manifest['nodes'].items():
                instance = (driver if node == self.binding_config['node_id'] else
                            GRAPH_ID if self.binding_config['backend_source'] in n['source_ids'] else node + '-1')
                roster.update({source: instance for source in n['source_ids']})
            self.roster, self.driver_instance = roster, driver
            self._input('source_control', dict(self.base, kind='install', roster=roster, roster_sha256=digest(roster)))
        elif m['kind'] == 'installed':
            self._input('source_control', dict(self.base, kind='activate', roster_sha256=m['roster_sha256']))
        elif m['kind'] == 'activated':
            self.phase = 'discover'
            self._input('arm', dict(v=2, kind='discover', robot_id=self.robot_id, resource=self.resource,
                                    boot_id=self.clock.boot_id, simulated=self.simulated,
                                    driver_instance=self.driver_instance, operation_id='discover',
                                    valid_until_ns=str(self.clock.monotonic_ns() + 500 * MS)))

    def _state(self, m, now):
        kind = m.get('kind')
        if kind == 'discovery' and self.phase == 'discover':
            self.binding = dict(robot_id=self.robot_id, resource=self.resource, boot_id=self.clock.boot_id,
                                driver_instance=self.driver_instance, backend_instance=GRAPH_ID,
                                gate_instance=self.roster[self.binding_config['gate_source']], graph_id=GRAPH_ID)
            self.phase = 'bind'
            self._input('arm', dict(v=2, kind='bind_disarmed', binding=self.binding, simulated=self.simulated,
                                    operation_id='bind', bind_nonce=m['bind_nonce'], valid_until_ns=str(now + 500 * MS)))
        elif kind == 'bound' and self.phase == 'bind':
            self.phase = 'ready_wait'
            self._fence('revoke', 1, 'startup', epoch='1')
            self._health(now)
        elif kind == 'feedback':
            self.feedback.append(dict(m, at_ns=now))
            self._on_feedback(m, now)

    def _fence(self, kind, seq, operation, *, epoch):
        request = dict(binding=self.binding, simulated=self.simulated, kind=kind, operation_id=operation,
                       control_epoch=epoch)
        if kind == 'revoke':
            request.update(stop_revision='0')
        else:
            request.update(task_id='task', backend_goal_id='goal')
        self._input('cmd_vel', self._message(kind, request=request, fence_seq=str(seq)))

    def _health(self, now):
        self.health_seq += 1
        self.next_health = now + HEALTH_PERIOD_NS
        self._input('cmd_vel', self._message('health', sequence=str(self.health_seq), issued_at_ns=str(now),
                                             valid_until_ns=str(now + HEALTH_VALID_NS)))

    def _on_feedback(self, m, now):
        if self.phase == 'ready_wait' and m['valid'] and m['local_reset_ready'] and now > 0:
            attempt = dict(binding=self.binding, simulated=self.simulated, attempt_id='arm', expected_epoch='1',
                           new_epoch='2', stop_revision='0', reason='nav-double',
                           **{'D_' + k: str(now + v) for k, v in BUDGETS_NS.items()})
            self.phase = 'arming'
            self._input('arm', self._message('prepare_arm', attempt=attempt, fence_seq='1'))
        elif self.phase == 'arming' and m['armed']:
            self.phase, self.armed_at, self.next_command = 'drive', now, now
        elif self.phase == 'settle' and self._stopped_after(m, self.retired_at):
            self.evidence_at = now
            self._revoke(now)
        elif self.phase == 'revoke' and not m['armed']:
            self.phase = 'done'

    @staticmethod
    def _stopped_after(m, t):
        """Stop evidence: every role valid and sampled after t, and the base still."""
        return (m['valid'] and m['linear_speed_m_s'] == 0 and m['angular_speed_rad_s'] == 0
                and all(s['valid'] and int(s['source_timestamp']['value_ns']) > t for s in m['sources'].values()))

    def _revoke(self, now):
        self.phase, self.revoked_at = 'revoke', now
        self._fence('revoke', 3, 'stop-2', epoch='2')

    # cmd_gate, the IMU
    def _act(self, now):
        if self.next_health is not None and now >= self.next_health and self.phase not in ('revoke', 'done'):
            self._health(now)
        if self.phase == 'drive' and now >= self.next_command and self.truth:
            self.next_command = now + COMMAND_PERIOD_NS
            v, w = self._control()
            if v is None:
                if self.trigger:
                    path, action = self.trigger
                    Path(path).write_text(json.dumps(dict(action=action)))
                self.phase, self.retired_at = 'settle', now
                self._fence('retire', 2, self.retire_operation, epoch='2')
                return
            self.cmd_seq += 1
            self._input('cmd_vel', self._message(
                'motion', control_epoch='2', task_id='task', backend_goal_id='goal', fence_seq='1',
                cmd_seq=str(self.cmd_seq), issued_at_ns=str(now), valid_until_ns=str(now + COMMAND_VALID_NS),
                hard_deadline_ns=str(now + 950 * MS), gate_lease_ns=str(now + 500 * MS), vx=v, wz=w))
        elif self.phase == 'settle' and now - self.retired_at >= SETTLE_LIMIT_NS:
            self._revoke(now)

    def _control(self):
        """(v, w) toward the goal from the newest truth pose, or (None, None) once there (position and heading)."""
        pose = self.truth[-1]['pose']
        dx, dy = self.goal[0] - pose['x'], self.goal[1] - pose['y']
        distance = math.hypot(dx, dy)
        if distance > self.position_tolerance:
            error = wrap(math.atan2(dy, dx) - pose['yaw'])
            w = max(-self.max_w, min(self.max_w, 2. * error))
            return (0. if abs(error) > .25 else min(self.speed, max(.05, distance))), round(w, 3)
        error = wrap(self.goal[2] - pose['yaw'])
        if abs(error) > self.yaw_tolerance:
            w = max(-self.max_w, min(self.max_w, 2. * error))
            return 0., round(math.copysign(max(abs(w), .05), w), 3)
        return None, None

    def _imu(self, truth):
        role = self.execution['authority']['sources']['yaw_motion']['source_id']
        self.imu_seq += 1
        self._input('feedback_imu', dict(
            source_id=role, source_instance=self.roster[role], seq=str(self.imu_seq),
            source_timestamp=dict(truth['source_timestamp']), simulated=True, valid=bool(truth['valid']),
            frame=self.execution['imu']['frame'], angular_velocity_unit='rad/s',
            angular_velocity=dict(x=0., y=0., z=truth['yaw_rate'])))

    def distance_to_goal(self):
        pose = self.truth[-1]['pose']
        return math.hypot(self.goal[0] - pose['x'], self.goal[1] - pose['y'])


def decode_motion(data_hex):
    """0x111: four big-endian int16 (linear mm/s, angular 0.001 rad/s, lateral, steering 0.001 rad)."""
    data = bytes.fromhex(data_hex)
    if len(data) != 8:
        raise AssertionError('a 0x111 frame of %d bytes' % len(data))
    return tuple(int.from_bytes(data[i:i + 2], 'big', signed=True) for i in range(0, 8, 2))


def check_trace(trace):
    """What Dora Nav's evidence requires of a chassis trace (README "Package robots"): complete; every frame written
    to the plant recorded with its fields and a motion, zero or arm permit; every 0x111 eight bytes; every nonzero
    0x111 under a motion permit with all its fields, sent before that permit ran out."""
    assert not [e for e in trace if e['kind'] == 'trace_incomplete'], 'trace_incomplete'
    for e in (e for e in trace if e['kind'] == 'send'):
        assert SEND_FIELDS <= set(e) and type(e['can_id']) is int, e
        assert set(e['permit']) == {'kind', 'message'} and e['permit']['kind'] in ('motion', 'zero', 'arm'), e
        if e['can_id'] == 0x111 and any(decode_motion(e['data_hex'])):
            message = e['permit']['message']
            assert e['permit']['kind'] == 'motion' and all(k in message for k in MOTION_FIELDS), e
            assert e['at_ns'] < min(int(message['valid_until_ns']), int(message['hard_deadline_ns'])), e


def check_truth(truth, run_id):
    """plant_truth as Dora Nav's doubles read it (README "Package robots"): test.plant_truth/v1 of this run, simulated,
    stamped in the boot clock domain, seq up by one per sample."""
    assert truth, 'no plant_truth'
    first = int(truth[0]['seq'])
    for i, t in enumerate(truth):
        assert TRUTH_FIELDS <= set(t) and t['schema'] == 'test.plant_truth/v1' and t['run_id'] == run_id, t
        assert t['simulated'] is True and int(t['seq']) == first + i, t
        assert t['source_timestamp']['clock_domain'] == t['boot_id'] and set(t['pose']) == {'x', 'y', 'yaw'}, t

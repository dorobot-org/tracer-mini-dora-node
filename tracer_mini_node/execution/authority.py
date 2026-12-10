"""Pure, serialized /2 authority. No transport, device, or optimistic arming.

From agilex-hunter-dora-node 61dfbc7 (execution/authority.py); the Tracer Mini is differential drive, so the
Hunter's Ackermann geometry check is replaced by DifferentialLimits and 0x111 carries the angular rate.

The caller must call can_send immediately before a write and confirm_sent only
on success, on the same serialized loop as input handling. can_send refuses a
motion frame with less than send_guard_ns left before its permit deadline. A frame is an owned
permit, not just CAN bytes; removing it from the queue does not authorize it.
A motion command that is correctly bound and sequenced but arrives past its
valid_until or command_max_age only stops output; every other defect disarms.
"""
from collections import deque
from copy import deepcopy
from .tree import tree_copy
from dataclasses import dataclass
import json
import math
import secrets
from . import compiled_schema, wire
from .wire import encode_message, U64_MAX
from ..client import agilex_v2 as ag

# The Hunter's Ackermann geometry. A Tracer Mini authority refuses a configuration that carries any of it, so a profile
# written for an Ackermann base cannot pass as a differential one.
ACKERMANN_KEYS = ('wheelbase', 'max_steering_angle', 'track_width', 'max_inner_steer')
DIFFERENTIAL_KEYS = ('min_battery_v', 'max_v', 'max_reverse', 'max_angular')


@dataclass(frozen=True)
class DifferentialLimits:
    """A differential base: vx in [-max_reverse, max_v] m/s and |wz| <= max_angular rad/s, both finite. Turning in
    place (vx 0, wz not 0) is allowed; max_reverse 0 allows no reversing."""
    max_v: float
    max_reverse: float
    max_angular: float
    min_battery_v: float

    def check_motion(self, vx, wz) -> None:
        for x in (vx, wz):
            if type(x) not in (float, int) or not math.isfinite(x):
                raise ValueError('kinematic limits')
        if not -self.max_reverse <= vx <= self.max_v or abs(wz) > self.max_angular:
            raise ValueError('kinematic limits')


def validated(kind, value):
    """Validate once and return an owned value.

    Same checks and result as json.loads(encode_message(kind, value)): one
    structural walk of the caller's value, the size limit on its canonical bytes,
    then schema and semantic checks on the owned canonical copy (compiled_schema:
    the same checks, compiled once instead of interpreted per message). It skips only
    re-walking and strictly re-parsing bytes the codec has just produced from a
    dict (no duplicate keys or non-finite numbers are possible there); a test
    pins equality with the reference path for valid and invalid messages.
    """
    if isinstance(value, wire.Message):
        return json.loads(encode_message(kind, value))
    compiled_schema.tree(value)
    raw = wire._canonical(value)
    if len(raw) > wire.MAX_BYTES:
        raise ValueError('wire size/type')
    owned = json.loads(raw)
    try:
        compiled_schema.validate(kind, owned)  # the codec's checks, compiled once (P4B shakedown 6)
    except (KeyError, TypeError, OverflowError, UnicodeError, RecursionError) as error:
        raise ValueError('invalid ' + str(kind)) from error
    return owned


@dataclass(frozen=True)
class AuthorizedFrame:
    can_id: int
    data: bytes
    permission: bytes
    generation: int
    ticket: int


class DriverAuthority:
    def __init__(self, config, driver_instance, clock):
        self.config = deepcopy(config)
        self.clock = clock
        self.driver_instance = driver_instance
        for key in ('nonce_ttl_ns', 'command_max_age_ns', 'health_max_ttl_ns',
                    'feedback_max_age_ns', 'max_records'):
            if type(config[key]) is not int or not 0 < config[key] <= U64_MAX:
                raise ValueError('positive bound required: ' + key)
        if any(key in config for key in ACKERMANN_KEYS):
            raise ValueError('Ackermann geometry on a differential robot')
        for key in DIFFERENTIAL_KEYS:
            # max_reverse 0 is no reversing (Dora Nav's kinematics.max_reverse default); every other limit is positive.
            if (type(config.get(key)) not in (float, int) or not math.isfinite(config[key])
                    or config[key] < 0 or (config[key] == 0 and key != 'max_reverse')):
                raise ValueError('finite limit required: ' + key)
        self.limits = DifferentialLimits(**{key: config[key] for key in DIFFERENTIAL_KEYS})
        # Permit left at the pre-send check must cover the check-to-write gap,
        # so a motion frame cannot reach the wire after its deadline.
        guard = config['send_guard_ns']
        if type(guard) is not int or not 0 < guard < config['command_max_age_ns']:
            raise ValueError('send guard must be positive and shorter than command age')
        if type(config['simulated']) is not bool:
            raise ValueError('simulation mode required')
        confirmation = config.get('confirmation', 'unavailable')
        if confirmation not in ('unavailable', 'simulated_test') or (confirmation == 'simulated_test' and not config['simulated']):
            raise ValueError('no verified hardware confirmation channel')
        if set(config['sources']) != {'system', 'linear_motion', 'yaw_motion'}:
            raise ValueError('three observation roles required')
        self.binding = None
        self._now = None
        self._fatal = False
        self._state = 'disarmed'
        self._epoch = None
        self._revision = 0
        self._fence = 0
        self._last_fence = None
        self._records = {}
        self._retired = set()
        self._pending = None
        self._attempt_id = None
        self._sent_at = None
        self._health_seq = 0
        self._health_until = 0
        self._sources = {}
        self._feedback = None
        self._command_seq = 0
        self._active = None
        self._target = None
        self._queue = deque()
        self._generation = 0
        self._ticket = 0
        self._issued = {}
        self._nonce = secrets.token_hex(16)
        self._nonce_deadline = None
        self._bound_ack = None

    def _time(self, now):
        if self._fatal:
            return False
        if type(now) is not int or not 0 <= now <= U64_MAX or (self._now is not None and now < self._now):
            self._fatal = True
            self._stop('clock_rollback')
            return False
        self._now = now
        return not self._fatal

    def _frame(self, kind, can_id, data, message=None):
        self._ticket += 1
        permit = json.dumps({'kind': kind, 'message': message}, sort_keys=True, separators=(',', ':')).encode()
        frame = AuthorizedFrame(can_id, bytes(data), permit, self._generation, self._ticket)
        self._issued[frame.ticket] = frame
        self._queue.append(frame)

    def _clear(self):
        self._generation += 1
        self._queue.clear()
        self._issued.clear()
        self._active = None

    def _zero(self):
        self._frame('zero', ag.MOTION_CMD_ID, ag.encode_motion_cmd(0, 0))

    def _stop(self, reason):
        self._state = 'disarmed'
        self._target = None
        self._pending = None
        self._sent_at = None
        self._clear()
        self._zero()
        self.reason = reason

    def _wire(self, kind, message):
        return validated(kind, message)

    def _bound(self, message):
        return self.binding is not None and message['binding'] == self.binding and message['simulated'] == self.config['simulated']

    def _identity(self, message):
        return all(message[k] == self.config[k] for k in ('robot_id', 'resource', 'boot_id', 'simulated')) and message['driver_instance'] == self.driver_instance

    def _remember(self, key, message):
        raw = json.dumps(message, sort_keys=True, separators=(',', ':'))
        if key in self._records:
            if self._records[key] != raw:
                self._fatal = True
                self._stop('operation_conflict')
                return 'reject'
            return 'duplicate'
        if len(self._records) >= self.config['max_records']:
            self._stop('capacity')
            return 'reject'
        self._records[key] = raw
        return 'new'

    def discovery(self, now_ns):
        if not self._time(now_ns):
            return None
        if self._nonce_deadline is None:
            self._nonce_deadline = min(U64_MAX, now_ns + self.config['nonce_ttl_ns'])
        return dict(v=2, kind='discovery', operation_id='discovery',
                    robot_id=self.config['robot_id'], resource=self.config['resource'],
                    boot_id=self.config['boot_id'], simulated=self.config['simulated'],
                    driver_instance=self.driver_instance, bind_nonce=self._nonce or 'consumed',
                    valid_until_ns=str(self._nonce_deadline), state=self._state)

    def authorization(self):
        return dict(state=self._state, control_epoch=str(self._epoch) if self._epoch else None,
                    attempt_id=self._attempt_id, gate_instance=self.binding['gate_instance'] if self.binding else None,
                    applied_fence_seq=str(self._fence), last_fence=tree_copy(self._last_fence))

    def on_arm(self, message, now_ns):
        if not self._time(now_ns): return []
        self.tick(now_ns)
        try:
            m = self._wire('DriverArm', message)
            if m['kind'] == 'discover':
                if not self._identity(m) or now_ns >= int(m['valid_until_ns']): raise ValueError('discovery scope')
                answer = self.discovery(now_ns)
                answer['operation_id'] = m['operation_id']
                return [answer]
            if m['kind'] == 'bind_disarmed':
                b = m['binding']
                if not self._identity(dict(b, simulated=m['simulated'])): raise ValueError('binding scope')
                record = self._remember('bind:' + m['operation_id'], m)
                if record != 'new': return [deepcopy(self._bound_ack)] if record == 'duplicate' and self._bound_ack else []
                if self.binding is not None or self._nonce_deadline is None or now_ns >= min(self._nonce_deadline, int(m['valid_until_ns'])) or m['bind_nonce'] != self._nonce:
                    raise ValueError('binding nonce')
                self.binding = deepcopy(b)
                self._nonce = ''
                self._bound_ack = dict(v=2, kind='bound', binding=deepcopy(b),
                                       simulated=m['simulated'], operation_id=m['operation_id'],
                                       bind_nonce=m['bind_nonce'], state='disarmed')
                return [deepcopy(self._bound_ack)]
            if not self._bound(m): raise ValueError('arm binding')
            a = m['attempt']
            if self._remember('arm:' + a['attempt_id'], m) != 'new': return []
            if (self._state != 'disarmed' or self._epoch != int(a['expected_epoch'])
                    or self._fence != int(m['fence_seq']) or self._revision != int(a['stop_revision'])
                    or self.config.get('confirmation', 'unavailable') != 'simulated_test'
                    or now_ns >= int(a['D_driver']) or not self._ready(now_ns)
                    or not self._feedback['local_reset_ready']):
                raise ValueError('arm prerequisite')
            self._clear()
            self._pending = deepcopy(a)
            self._attempt_id = a['attempt_id']
            self._epoch = int(a['new_epoch'])
            self._state = 'arming'
            self._sent_at = None
            self._frame('arm', ag.CTRL_MODE_ID, ag.encode_ctrl_mode(ag.CONTROL_CAN), m)
            # Zero is safe but must not obscure the first real motion command.
            self._zero()
            return [dict(kind='authorization', value=self.authorization())]
        except (ValueError, TypeError, KeyError):
            self._stop('invalid_arm')
            return []

    def _source_fresh(self, source, now):
        stamp = source.get('source_timestamp')
        if not source['valid'] or stamp is None or stamp['clock_domain'] != self.config['boot_id']: return False
        low = int(stamp['value_ns']) - int(stamp['uncertainty_ns'])
        high = int(stamp['value_ns']) + int(stamp['uncertainty_ns'])
        return high <= now and now - low < self.config['feedback_max_age_ns']

    def _ready(self, now):
        if now >= self._health_until or self._feedback is None: return False
        if not all(self._source_fresh(s, now) for s in self._sources.values()) or len(self._sources) != 3: return False
        system = self._sources['system']['values']
        return (self._feedback['valid'] and self._feedback['fault_clear']
                and system['vehicle_state'] == 0 and system['error_code'] == 0
                and system['control_mode'] in (ag.CONTROL_STANDBY, ag.CONTROL_CAN)
                and system['battery_v'] >= self.config['min_battery_v'])

    def on_feedback(self, snapshot, now_ns):
        if not self._time(now_ns): return []
        try:
            m = self._wire('DriverFeedback', snapshot)
            if not self._bound(m): raise ValueError('feedback binding')
            # Negative information must be evaluated even on an old publication.
            if not m['valid'] or not m['fault_clear']: raise ValueError('unsafe feedback')
            for role, source in m['sources'].items():
                expected = self.config['sources'][role]
                if any(source[k] != expected[k] for k in ('source_id', 'source_instance')) or not self._source_fresh(source, now_ns):
                    raise ValueError('invalid source')
                values = source['values']
                keys = {'system': ('vehicle_state', 'control_mode', 'error_code', 'battery_v'),
                        'linear_motion': ('linear_m_s',), 'yaw_motion': ('yaw_rad_s',)}[role]
                if any(k not in values or type(values[k]) not in (float, int) for k in keys): raise ValueError('role values')
                if role == 'system' and (values['vehicle_state'] != 0 or values['error_code'] != 0 or values['control_mode'] not in (ag.CONTROL_STANDBY, ag.CONTROL_CAN)):
                    raise ValueError('system unsafe')
                previous = self._sources.get(role)
                if previous:
                    seq, old = int(source['seq']), int(previous['seq'])
                    if seq < old: continue
                    if seq == old:
                        if source != previous: raise ValueError('source sequence conflict')
                        continue
                    if int(source['source_timestamp']['value_ns']) < int(previous['source_timestamp']['value_ns']): raise ValueError('source time rollback')
                self._sources[role] = tree_copy(source)
            self._feedback = m  # fresh parse owned here; stored sources are copied above
            if self._state == 'arming' and self._pending and self._sent_at is not None:
                system = self._sources['system']
                stamp = system['source_timestamp']
                if (int(stamp['value_ns']) - int(stamp['uncertainty_ns']) > self._sent_at
                        and system['values']['control_mode'] == ag.CONTROL_CAN and self._ready(now_ns)
                        and now_ns < int(self._pending['D_driver'])):
                    self._state = 'armed'
                    self._pending = None
                    self._clear()
            if self._state == 'armed' and self._sources['system']['values']['control_mode'] != ag.CONTROL_CAN:
                raise ValueError('CAN authority lost')
        except (ValueError, TypeError, KeyError):
            self._stop('unsafe_feedback')
            self._feedback = None
        self.tick(now_ns)
        return [dict(kind='authorization', value=self.authorization())]

    def on_command(self, message, now_ns):
        if not self._time(now_ns): return []
        self.tick(now_ns)
        try:
            m = self._wire('DriverCommand', message)
            kind = m['kind']
            if kind == 'stop_unbound':
                if not self._identity(m): raise ValueError('stop scope')
                record = self._remember('unbound:' + m['operation_id'], m)
                if record == 'duplicate': return []
                self._stop('unbound_stop')
                self.binding = None
                self._nonce = secrets.token_hex(16)
                self._nonce_deadline = min(U64_MAX, now_ns + self.config['nonce_ttl_ns'])
                self._health_until = 0
                self._sources.clear()
                self._feedback = None
                self._epoch = None
                self._fence = 0
                self._last_fence = None
                return []
            if not self._bound(m): raise ValueError('command binding')
            if kind in ('revoke', 'retire'):
                r = m['request']
                status = self._remember('fence:' + r['operation_id'], m)
                if status != 'new':
                    if status == 'duplicate' and self._last_fence is not None and self._last_fence['request']==r and int(m['fence_seq'])==self._fence:
                        return [dict(kind='fence_applied',value=tree_copy(self._last_fence))]
                    return []
                seq, epoch = int(m['fence_seq']), int(r['control_epoch'])
                if seq <= self._fence or (self._epoch is not None and epoch < self._epoch): raise ValueError('fence rollback')
                if kind == 'retire':
                    if epoch != self._epoch: raise ValueError('retire epoch')
                    target = (epoch, r['task_id'], r['backend_goal_id'])
                    if target in self._retired or (self._target is not None and self._target != target):
                        return []  # A target-specific fence cannot withdraw its successor.
                    self._retired.add(target)
                    if self._target == target: self._target = None
                    self._clear()
                    self._zero()
                else:
                    self._stop('revoke')
                    self._epoch = epoch
                    self._revision = int(r['stop_revision'])
                self._fence = seq
                self._last_fence = dict(request=tree_copy(r), fence_seq=str(seq), applied_fence_seq=str(seq))
                return [dict(kind='fence_applied', value=tree_copy(self._last_fence))]
            if kind == 'health':
                seq, issued, until = (int(m[k]) for k in ('sequence', 'issued_at_ns', 'valid_until_ns'))
                if seq <= self._health_seq: return []
                if issued > now_ns or now_ns >= until or until - issued > self.config['health_max_ttl_ns']: raise ValueError('health expiry')
                self._health_seq, self._health_until = seq, until
            elif kind == 'idle_zero':
                self._clear()
                self._zero()
            elif kind == 'motion':
                if (not self._motion_valid(m, now_ns, timely=False) or int(m['cmd_seq']) <= self._command_seq
                        or int(m['issued_at_ns']) > now_ns):
                    raise ValueError('motion permit')
                vx, wz = m['vx'], m['wz']
                self.limits.check_motion(vx, wz)
                self._command_seq = int(m['cmd_seq'])
                if not self._timely(m, now_ns):
                    self._late_motion(m, now_ns)
                    return []
                self._clear()
                self._active = tree_copy(m)
                self._target = (self._epoch, m['task_id'], m['backend_goal_id'])
                self._frame('motion', ag.MOTION_CMD_ID, ag.encode_motion_cmd(vx, wz), m)
            return []
        except (ValueError, TypeError, KeyError, OverflowError):
            self._stop('invalid_command')
            return []

    def _motion_valid(self, m, now, timely=True):
        return (self._state == 'armed' and self._bound(m) and self._ready(now)
                and int(m['control_epoch']) == self._epoch and int(m['fence_seq']) == self._fence
                and self._target in (None, (self._epoch, m['task_id'], m['backend_goal_id']))
                and (self._epoch, m['task_id'], m['backend_goal_id']) not in self._retired
                and (not timely or self._timely(m, now)))

    def _timely(self, m, now):
        return (int(m['issued_at_ns']) <= now < int(m['valid_until_ns'])
                and now - int(m['issued_at_ns']) < self.config['command_max_age_ns'])

    def _late_motion(self, m, now):
        """A motion that passed every other check but arrived outside its time window.

        Transport lateness, not an invalid command: stop output and keep the epoch
        (design §15: the driver only accepts unexpired commands and the task
        watchdog ends motion). Its cmd_seq is consumed, so a replay still disarms.
        """
        self._clear()
        self._zero()

    def tick(self, now_ns):
        if not self._time(now_ns): return []
        if self._state != 'disarmed' and (not self._ready(now_ns)
                or (self._pending and now_ns >= int(self._pending['D_driver']))):
            self._stop('authority_expired')
        elif self._active and not self._motion_valid(self._active, now_ns):
            self._clear()
            self._zero()
        return []

    def can_send(self, frame, now_ns):
        return self._permitted(frame, now_ns, self.config['send_guard_ns'])

    def _permitted(self, frame, now_ns, guard_ns):
        self.tick(now_ns)
        if frame is None or self._issued.get(frame.ticket) != frame or frame.generation != self._generation: return False
        permit = json.loads(frame.permission)
        if permit['kind'] == 'zero': return True
        if self._fatal: return False
        if permit['kind'] == 'arm':
            return (self._state == 'arming' and self._pending == permit['message']['attempt']
                    and self._sent_at is None and now_ns < int(self._pending['D_driver']) and self._ready(now_ns))
        m = permit['message']
        return (self._motion_valid(m, now_ns)
                and now_ns + guard_ns < min(int(m['valid_until_ns']), int(m['hard_deadline_ns'])))

    def next_send(self, now_ns):
        self.tick(now_ns)
        while self._queue:
            frame = self._queue.popleft()
            if self.can_send(frame, now_ns): return frame
            self._issued.pop(frame.ticket, None)
        return None

    def confirm_sent(self, frame, now_ns):
        # The write already happened: confirm against the real deadline only.
        if not self._permitted(frame, now_ns, 0): return False
        self._issued.pop(frame.ticket, None)
        if json.loads(frame.permission)['kind'] == 'arm': self._sent_at = now_ns
        return True

    def send_failed(self, now_ns):
        self._time(now_ns)
        self._stop('send_failed')

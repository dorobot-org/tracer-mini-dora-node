"""The Tracer Mini's /2 stack on its own CAN traffic: the four candumps in tests/data (recorded 2026-11-22 on can_usb
by the /1 node, candump -L) replayed offline with the values of robots/agilex_tracer_mini/execution_v2.yaml.

Two layers, both on a synthetic clock with an exact realtime -> monotonic offset, no socket and no CAN:
- feedback: tracer_mini_node.execution.replay (the JSONL observation replay), one 20 ms tick at a time, four tick
  phases and timestamp latency bounds 0, 2 and 5 ms;
- authority: ExecutionRuntime fed by a candump transport (the production TimestampMapper brackets every drain), armed
  at the recording's own 421#01 the way Dora Nav would arm it, with a synthetic IMU for yaw_motion.
Only the base's frames (0x211, 0x221) are measurements; the recorded 0x111 / 0x421 were the /1 node's own commands."""
import copy
import gzip
import os
import re

import pytest

from tracer_mini_node.client import agilex_v2 as ag
from tracer_mini_node.execution.feedback import FeedbackConfig, SourcePolicy
from tracer_mini_node.execution.replay import replay
from tracer_mini_node.execution.runtime import ExecutionRuntime
from tracer_mini_node.execution.socketcan_time import ReceivedFrame
from tracer_mini_node.execution.source_time import ClockSegment

from .test_execution_runtime import activate, config as runtime_config, message

yaml = pytest.importorskip('yaml')
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MS = 1_000_000
TICK = 20 * MS                       # the chassis tick (dora/timer/millis/20)
PHASES = (0, 5 * MS, 10 * MS, 15 * MS)
LATENCIES = (0, 2 * MS, 5 * MS)
BRACKET = 20 * 1000                  # mono_before..mono_after of the clock read (20 us)
RECORDINGS = ('t2_arm', 't2_rc', 't6_go1', 'cablepull1')
BASE_IDS = (ag.SYSTEM_STATE_ID, ag.MOTION_STATE_ID)
ROLES = ('system', 'linear_motion', 'yaw_motion')
LINE = re.compile(r'^\((\d+)\.(\d{6})\)\s+\S+\s+([0-9A-Fa-f]{3})#([0-9A-Fa-f]{0,16})$')


def load(name):
    """[(kernel realtime ns, can id, data)] in file order."""
    frames = []
    with gzip.open(os.path.join(ROOT, 'tests', 'data', name + '.candump.gz'), 'rt') as f:
        for line in f:
            m = LINE.match(line.strip())
            assert m, line
            s, us, cid, data = m.groups()
            frames.append((int(s) * 10**9 + int(us) * 1000, int(cid, 16), bytes.fromhex(data)))
    return frames


_LOADED = {}


def frames_of(name):
    if name not in _LOADED:
        _LOADED[name] = load(name)
    return _LOADED[name]


def overlay():
    with open(os.path.join(ROOT, 'robots', 'agilex_tracer_mini', 'execution_v2.yaml')) as f:
        return yaml.safe_load(f)


def policies_of(o):
    return {r: (o['feedback'][r]['max_age_ns'], o['feedback'][r]['max_gap_ns']) for r in ROLES}


def around(frames, start, end):
    return [f for f in frames if start <= f[0] <= end]


def base(frames):
    return [f for f in frames if f[1] in BASE_IDS]


def silences(frames, longer_than=1000 * MS):
    """(last frame before, first frame after) of every base silence longer than 1 s: the cable pull."""
    b = [t for t, _, _ in base(frames)]
    return [(x, y) for x, y in zip(b, b[1:]) if y - x > longer_than]


def disturbed(t, frames, tail=1500 * MS):
    """Inside a base silence or the 1.5 s after it (the reconnect is irregular for 0.84 s)."""
    return any(x <= t <= y + tail for x, y in silences(frames))


def mode_frames(frames, mode):
    return [t for t, c, d in frames if c == ag.CTRL_MODE_ID and d[:1] == bytes([mode])]


# ------------------------------------------------------------------ feedback layer (replay.py)

def feedback_validity(frames, policies, *, phase, latency, rotation, imu_frame):
    """[(tick realtime ns, valid)] at the end of every 20 ms tick; a frame is drained at the first tick after it."""
    origin = base(frames)[0][0] - 10**9                     # monotonic = realtime - origin
    cfg = FeedbackConfig(robot_id='tracer', resource='base', boot_id='boot', driver_instance='driver',
                         backend_instance='nav', gate_instance='gate', source_id='chassis', simulated=True,
                         sources={r: SourcePolicy(r, r + '-1', age, gap, 0.) for r, (age, gap) in policies.items()},
                         queue_capacity=4096)
    segment = ClockSegment('m', 'boot', 0, 2**63 - 1, -origin, -origin)
    b, out, holder = base(frames), [], [{}]

    def rows():
        i, seq, T, k = 0, 0, b[0][0] + phase, 0
        while T <= b[-1][0] + TICK:
            now = T - origin
            while i < len(b) and b[i][0] <= T:
                ts, cid, data = b[i]
                seq, i = seq + 1, i + 1
                yield dict(kind='can', now_ns=now, capture_seq=seq, can_id=cid, flags=0, data_hex=data.hex(),
                           receipt_realtime_ns=ts, mapping_id='m', latency_bound_ns=latency)
            k += 1
            stamp = dict(clock_domain='boot', value_ns=now - MS, uncertainty_ns=0)     # a synthetic IMU, 1 ms old
            yield dict(kind='imu', now_ns=now, payload=dict(
                source_id='yaw_motion', source_instance='yaw_motion-1', seq=k, source_timestamp=stamp,
                simulated=True, valid=True, frame=imu_frame, angular_velocity=dict(x=0., y=0., z=0.),
                angular_velocity_unit='rad/s'))
            yield dict(kind='tick', now_ns=now)
            # replay is lazy: by the time it asks for the next row, the tick's snapshots have been consumed below.
            out.append((T, bool(holder[0].get('valid'))))
            T += TICK

    for snapshot in replay(rows(), config=cfg, clock_segments=[segment], imu_frame=imu_frame,
                           base_rotation=tuple(map(tuple, rotation))):
        holder[0] = snapshot
    return out


def normal_invalid(frames, validity):
    """Invalid ticks after the first valid one, outside the cable pull."""
    first = next((i for i, (_, ok) in enumerate(validity) if ok), None)
    assert first is not None, 'never valid'
    return [T for T, ok in validity[first:] if not ok and not disturbed(T, frames)]


@pytest.mark.parametrize('latency', LATENCIES, ids=lambda n: '%dms' % (n // MS))
@pytest.mark.parametrize('phase', PHASES, ids=lambda n: 'phase%d' % (n // MS))
@pytest.mark.parametrize('name', RECORDINGS)
def test_normal_traffic_never_invalid(name, phase, latency):
    o = overlay()
    frames = frames_of(name)
    validity = feedback_validity(frames, policies_of(o), phase=phase, latency=latency,
                                 rotation=o['imu']['rotation'], imu_frame=o['imu']['frame'])
    assert normal_invalid(frames, validity) == []


def test_hunter_plant_thresholds_fail_on_tracer():
    """500/150 ms for every role (the Hunter SE test plant's values): every 200 ms 0x211 breaks the 150 ms gap rule,
    so the Tracer is almost never valid. The thresholds must come from the Tracer's own values."""
    o = overlay()
    frames = frames_of('t2_arm')
    validity = feedback_validity(frames, {r: (500 * MS, 150 * MS) for r in ROLES}, phase=0, latency=2 * MS,
                                 rotation=o['imu']['rotation'], imu_frame=o['imu']['frame'])
    valid = sum(ok for _, ok in validity)
    assert valid < len(validity) * .05
    sys_frames = [t for t, c, _ in base(frames) if c == ag.SYSTEM_STATE_ID]
    assert len(sys_frames) > 50 and valid < len(sys_frames)


def test_cable_pull_invalidates_within_120_ms():
    o = overlay()
    (pulled, back), = silences(frames_of('cablepull1'))
    frames = around(frames_of('cablepull1'), pulled - 3000 * MS, back + 2000 * MS)
    last_motion = max(t for t, c, _ in frames if c == ag.MOTION_STATE_ID and t <= pulled)
    for phase in PHASES:
        validity = feedback_validity(frames, policies_of(o), phase=phase, latency=5 * MS,
                                     rotation=o['imu']['rotation'], imu_frame=o['imu']['frame'])
        first_invalid = next(T for T, ok in validity if T > last_motion and not ok)
        assert first_invalid - last_motion <= 120 * MS
        assert not any(ok for T, ok in validity if first_invalid <= T < back)


# ------------------------------------------------------------------ authority layer (ExecutionRuntime)

class CandumpTransport:
    """recv() drains the recorded frames up to the clock read, then brackets that read like ExecutionSocketTransport:
    the production TimestampMapper maps every drained frame. send() records the driver's frames (no bus)."""

    def __init__(self, clock, mapper, frames, origin):
        self.clock, self.mapper, self.frames, self.origin = clock, mapper, frames, origin
        self.i, self.sent, self.closed = 0, [], False

    def recv(self):
        now = self.clock.monotonic_ns()
        realtime = now - BRACKET // 2 + self.origin
        drained = []
        while self.i < len(self.frames) and self.frames[self.i][0] <= realtime:
            drained.append(self.frames[self.i])
            self.i += 1
        segment = self.mapper.observe_bracket(now - BRACKET, realtime, now)
        return [ReceivedFrame(c, d, t, segment) for t, c, d in drained]

    def send(self, frame):
        self.sent.append((self.clock.monotonic_ns(), frame.can_id, bytes(frame.data)))

    def close(self):
        self.closed = True


class Run:
    """One recording through the runtime, health pulses and a synthetic IMU every tick."""

    def __init__(self, name, *, start_delay_ns=0, phase=0, frames=None):
        o = overlay()
        self.frames = frames_of(name) if frames is None else frames
        b = base(self.frames)
        self.origin = b[0][0] - 10**9
        cfg = runtime_config()
        a = cfg['authority']
        a.update(o['authority'], nonce_ttl_ns=1000 * MS, command_max_age_ns=200 * MS, send_guard_ns=2 * MS,
                 health_max_ttl_ns=300 * MS, max_records=128)
        cfg['feedback']['sources'] = {r: dict(max_age_ns=age, max_gap_ns=gap, error_bound=0.)
                                      for r, (age, gap) in policies_of(o).items()}
        cfg['feedback']['queue_capacity'] = 256
        cfg['clock'] = dict(o['clock'])
        cfg['imu'] = dict(frame=o['imu']['frame'], rotation=o['imu']['rotation'])
        cfg['max_frames_per_tick'] = 64
        self.budget = o['rearm_budgets_ns']
        self.clock = type('C', (), dict(boot_id='boot', now=0, monotonic_ns=lambda s: s.now))()
        self.out = []
        self.r = ExecutionRuntime(cfg, self.clock, None, lambda p, v: self.out.append((p, copy.deepcopy(v))))
        self.t = CandumpTransport(self.clock, self.r.mapper, self.frames, self.origin)
        self.r.transport = self.t
        self.b = activate(self.r)
        self.seq = self.imu_seq = 0
        self.T = b[0][0] - self.origin + phase + start_delay_ns     # monotonic time of the first tick
        self.clock.now = self.T
        request = dict(binding=self.b, simulated=True, kind='revoke', operation_id='stop', control_epoch='1',
                       stop_revision='0')
        self.r.on_event('cmd_vel', message(self.b, 'revoke', request=request, fence_seq='1'))
        self.states = []                            # (tick monotonic ns, authorization state)

    def mono(self, realtime):
        return realtime - self.origin

    def step(self):
        """One 20 ms tick: health, IMU, then the chassis tick."""
        now = self.clock.now = self.T
        self.seq += 1
        self.r.on_event('cmd_vel', message(self.b, 'health', sequence=str(self.seq), issued_at_ns=str(now),
                                           valid_until_ns=str(now + 200 * MS)))
        self.imu_seq += 1
        self.r.on_event('feedback_imu', dict(
            source_id='yaw_motion', source_instance='imu', seq=str(self.imu_seq),
            source_timestamp=dict(clock_domain='boot', value_ns=str(now - MS), uncertainty_ns='0'), simulated=True,
            valid=True, frame=self.r.config['imu']['frame'], angular_velocity_unit='rad/s',
            angular_velocity=dict(x=0., y=0., z=0.)))
        self.r.tick()
        self.states.append((now, self.state()))
        self.T += TICK

    def state(self):
        return self.r.authority.authorization()['state']

    def until(self, realtime):
        while self.T <= self.mono(realtime):
            self.step()

    def arm(self, attempt_id='arm'):
        """prepare_arm now, with the overlay's arm budgets (Dora Nav's D_driver < D_gate < D_relay < D_provider)."""
        a = self.r.authority.authorization()
        epoch = int(a['control_epoch'] or 1)
        now = self.clock.now
        attempt = dict(binding=self.b, simulated=True, attempt_id=attempt_id, expected_epoch=str(epoch),
                       new_epoch=str(epoch + 1), stop_revision='0', reason='replay',
                       **{'D_' + k: str(now + v) for k, v in self.budget.items()})
        self.r.on_event('arm', message(self.b, 'prepare_arm', attempt=attempt, fence_seq=a['applied_fence_seq']))
        return now

    def arm_when_ready(self, attempt_id='arm'):
        """Arm as soon as the published feedback allows a local reset, then wait for the confirmation."""
        while not any(p == 'state' and v.get('kind') == 'feedback' and v['local_reset_ready'] for p, v in self.out[-3:]):
            self.step()
        sent = self.arm(attempt_id)
        while self.state() == 'arming':
            self.step()
        return sent

    def arm_at_recorded_request(self):
        """Arm on the tick before the recording's 421#01: the driver's request leaves no later than the /1 node's."""
        (request,) = mode_frames(self.frames, ag.CONTROL_CAN)
        self.until(request - TICK)
        self.step()
        sent = self.arm()
        assert self.state() == 'arming'
        return sent

    def finish(self):
        self.until(self.frames[-1][0] + TICK)


def confirmation(run, sent):
    return next(T for T, s in run.states if T >= sent and s == 'armed') - sent


@pytest.mark.parametrize('name', RECORDINGS)
def test_arm_confirm_deadline(name):
    """The base confirms CAN mode on its next 0x211 (5 Hz): every recorded arm is confirmed within 300 ms."""
    run = Run(name)
    sent = run.arm_at_recorded_request()
    run.until(sent + run.origin + 400 * MS)
    assert confirmation(run, sent) <= 300 * MS
    mode_requests = [(T, d) for T, c, d in run.t.sent if c == ag.CTRL_MODE_ID]
    assert mode_requests[0] == (sent, ag.encode_ctrl_mode(ag.CONTROL_CAN))


def test_rc_takeover_invalidates():
    """The remote control takes over (control_mode 3): the first tick after that 0x211 disarms, and it stays so."""
    run = Run('t2_rc')
    run.arm_at_recorded_request()
    takeover = next(t for t, c, d in run.frames if c == ag.SYSTEM_STATE_ID and ag.decode_system_state(d)['control_mode']
                    == ag.CONTROL_RC)
    run.until(takeover - BRACKET)
    assert run.state() == 'armed'
    run.step()                       # the first tick that drains the mode-3 frame
    assert run.state() == 'disarmed' and run.r.authority.reason != 'invalid_command'
    run.finish()
    assert all(s != 'armed' for T, s in run.states if T > run.mono(takeover))


def still_in_can_mode(frames, after):
    """The recording with every 0x211 from `after` on reporting CAN mode: a base nobody sent 421#00 to."""
    out = []
    for t, c, d in frames:
        if c == ag.SYSTEM_STATE_ID and t >= after:
            v = ag.decode_system_state(d)
            d = ag.encode_system_state(v['vehicle_state'], ag.CONTROL_CAN, v['battery_v'], v['error_code'], v['count'])
        out.append((t, c, d))
    return out


@pytest.mark.parametrize('base_mode', ['recorded', 'still_can'])
def test_cable_pull_latches(base_mode):
    """Both streams stop for 4.06 s. The driver disarms within 120 ms of the last 0x221 and the reconnect never re-arms
    it: not with the recorded base (the /1 node sent 421#00 4 ms after it was back), and not with a base that still
    reports CAN mode. Only a fresh arm request starts arming again."""
    (pulled, back), = silences(frames_of('cablepull1'))
    frames = around(frames_of('cablepull1'), pulled - 3000 * MS, back + 2000 * MS)   # in CAN mode since 4.24 s
    if base_mode == 'still_can':
        frames = still_in_can_mode(frames, back)
    run = Run('cablepull1', frames=frames)
    sent = run.arm_when_ready()
    assert run.state() == 'armed' and confirmation(run, sent) <= 300 * MS
    last_motion = max(t for t, c, _ in run.frames if c == ag.MOTION_STATE_ID and t <= pulled)
    run.until(pulled - TICK)
    assert run.state() == 'armed'
    run.until(back + 1500 * MS)
    disarmed = next(T for T, s in run.states if T > run.mono(last_motion) and s != 'armed')
    assert disarmed - run.mono(last_motion) <= 120 * MS
    assert all(s == 'disarmed' for T, s in run.states if T >= disarmed)
    modes = {ag.decode_system_state(d)['control_mode'] for t, c, d in run.frames if c == ag.SYSTEM_STATE_ID and t >= back}
    assert modes == ({ag.CONTROL_STANDBY} if base_mode == 'recorded' else {ag.CONTROL_CAN})
    assert not [d for T, c, d in run.t.sent if c == ag.MOTION_CMD_ID and T >= disarmed and d != bytes(8)]
    sent = run.arm('rearm')                           # the fresh arm Dora Nav must ask for
    assert run.state() == 'arming'
    assert (sent, ag.CTRL_MODE_ID, ag.encode_ctrl_mode(ag.CONTROL_CAN)) in run.t.sent


def test_startup_queue_rejected():
    """Frames already queued when the node starts (1 s of traffic before its first clock read) are drained at the
    first tick; none of them can be mapped, so none is part of the first valid snapshot."""
    run = Run('t2_arm', start_delay_ns=1000 * MS)
    first_read = run.T - BRACKET
    run.step()
    assert run.t.i > 50                               # the queue was drained at that tick
    published = [v for p, v in run.out if p == 'state' and v.get('kind') == 'feedback']
    assert published and not any(v['valid'] for v in published)
    run.until(run.frames[0][0] + 2500 * MS)
    first = next(v for p, v in run.out if p == 'state' and v.get('kind') == 'feedback' and v['valid'])
    for role in ('system', 'linear_motion'):
        stamp = first['sources'][role]['source_timestamp']
        assert int(stamp['value_ns']) - int(stamp['uncertainty_ns']) >= first_read - 5 * MS

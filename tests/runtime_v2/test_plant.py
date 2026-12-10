"""The /2 runtime against the differential plant, with the Tracer Mini's own rates (0x211 at 5 Hz, 0x221 at 50 Hz), the
values of robots/agilex_tracer_mini/execution_v2.yaml and a synthetic IMU for yaw_motion. Simulation only: sockets and
the CAN opener are forbidden. Ported from agilex-hunter-dora-node 61dfbc7 (tests/runtime_v2/test_plant.py)."""
import copy
import math
import os

import pytest

from tracer_mini_node.client import agilex_v2 as ag
from tracer_mini_node.execution.runtime import ExecutionRuntime

from ..test_execution_runtime import Clock, activate, config, message
from .plant import PlantTransport

yaml = pytest.importorskip('yaml')
MS = 1_000_000
T0 = 1000 * MS     # the first tick: with a 5 ms latency bound a sample needs 5 ms of monotonic time before it
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def overlay():
    with open(os.path.join(ROOT, 'robots', 'agilex_tracer_mini', 'execution_v2.yaml')) as f:
        return yaml.safe_load(f)


def plant_config():
    return dict(run_id='plant-test', simulated=True, kinematics='differential', pose=dict(x=0., y=0., yaw=0.), battery_v=24.,
                system_period_ns=200 * MS, linear_period_ns=20 * MS, truth_period_ns=10 * MS, tick_timeout_ns=500 * MS,
                substep_ns=10 * MS, realtime_offset_ns=1000)


def runtime_config():
    o, cfg = overlay(), config()
    cfg['authority'].update(o['authority'], nonce_ttl_ns=1000 * MS, command_max_age_ns=200 * MS, send_guard_ns=2 * MS,
                            health_max_ttl_ns=1500 * MS)
    cfg['feedback']['sources'] = {r: dict(max_age_ns=v['max_age_ns'], max_gap_ns=v['max_gap_ns'], error_bound=v['error_bound'])
                                  for r, v in o['feedback'].items()}
    cfg['clock'] = dict(o['clock'])
    cfg['imu'] = dict(frame=o['imu']['frame'], rotation=o['imu']['rotation'])
    return cfg


@pytest.fixture(autouse=True)
def no_devices(monkeypatch):
    import socket
    from tracer_mini_node.client import can_bus

    def forbidden(*a, **k):
        raise AssertionError('device or socket used')
    monkeypatch.setattr(socket, 'socket', forbidden)
    monkeypatch.setattr(can_bus, 'open_can', forbidden)


class Rig:
    """Runtime + plant + a synthetic IMU that reports the plant's yaw rate, one sample per step."""

    def __init__(self, options=None, **authority):
        self.c, self.events, self.truth, self.records = Clock(), [], [], []
        cfg = runtime_config()
        cfg['authority'].update(authority)

        class Detached:
            def close(self):
                pass
        self.r = ExecutionRuntime(cfg, self.c, Detached(), lambda p, v: self.events.append((p, copy.deepcopy(v))))
        self.p = PlantTransport(self.c, self.r.mapper, dict(plant_config(), **(options or {})), self.truth.append,
                                self.records.append)
        self.r.transport = self.p
        self.b = activate(self.r)
        self.imu_seq = 0

    def imu(self):
        self.imu_seq += 1
        self.r.on_event('feedback_imu', dict(
            source_id='yaw_motion', source_instance='imu', seq=str(self.imu_seq),
            source_timestamp=dict(clock_domain='boot', value_ns=str(self.c.now), uncertainty_ns='0'), simulated=True,
            valid=True, frame=self.r.config['imu']['frame'], angular_velocity_unit='rad/s',
            angular_velocity=dict(x=0., y=0., z=self.p.yaw_rate)))

    def step(self, dt=10 * MS):
        self.c.now += dt
        self.imu()
        self.r.tick()

    def run_until(self, t):
        while self.c.now < t:
            self.step(min(10 * MS, t - self.c.now))

    def state(self):
        return self.r.authority.authorization()['state']

    def arm(self):
        """Fence, health, then prepare_arm 10 ms later with the overlay's arm budgets; armed on the next 0x211 (5 Hz)."""
        b, c = self.b, self.c
        c.now = T0
        request = dict(binding=b, simulated=True, kind='revoke', operation_id='stop', control_epoch='1', stop_revision='0')
        self.r.on_event('cmd_vel', message(b, 'revoke', request=request, fence_seq='1'))
        self.r.on_event('cmd_vel', message(b, 'health', sequence='1', issued_at_ns=str(T0), valid_until_ns=str(T0 + 1500 * MS)))
        self.imu()
        self.r.tick()
        self.run_until(T0 + 10 * MS)
        budgets = overlay()['rearm_budgets_ns']
        attempt = dict(binding=b, simulated=True, attempt_id='arm', expected_epoch='1', new_epoch='2', stop_revision='0',
                       reason='test', **{'D_' + k: str(c.now + v) for k, v in budgets.items()})
        self.r.on_event('arm', message(b, 'prepare_arm', attempt=attempt, fence_seq='1'))
        assert self.state() == 'arming'
        while self.state() == 'arming' and c.now < T0 + 10 * MS + budgets['driver']:
            self.step()
        assert self.state() == 'armed'
        self.armed_at = c.now
        return c.now

    def sends(self, kind='motion'):
        return [e for e in self.records if e['kind'] == 'send' and e['permit']['kind'] == kind]

    def feedback(self):
        return [v for p, v in self.events if p == 'state' and v.get('kind') == 'feedback']


def armed(options=None, **authority):
    rig = Rig(options, **authority)
    rig.arm()
    return rig


def motion(b, t0, v=.15, w=.07, seq=1, valid_ns=200 * MS):
    return message(b, 'motion', control_epoch='2', task_id='task', backend_goal_id='goal', fence_seq='1', cmd_seq=str(seq),
                   issued_at_ns=str(t0), valid_until_ns=str(t0 + valid_ns), hard_deadline_ns=str(t0 + 950 * MS),
                   gate_lease_ns=str(t0 + 500 * MS), vx=v, wz=w)   # deadlines are absolute


def fence(b, kind, seq, op, epoch='2'):
    request = dict(binding=b, simulated=True, kind=kind, operation_id=op, control_epoch=epoch)
    request.update(dict(stop_revision='0') if kind == 'revoke' else dict(task_id='task', backend_goal_id='goal'))
    return message(b, kind, request=request, fence_seq=str(seq))


def test_arm_confirms_on_the_next_system_frame_within_the_budget():
    rig = armed()
    assert T0 + 10 * MS < rig.armed_at <= T0 + 10 * MS + overlay()['rearm_budgets_ns']['driver']
    system = [e for e in rig.records if e['kind'] == 'sample' and e['role'] == 'system']
    assert [e['at_ns'] for e in system][:2] == [T0, rig.armed_at]          # 200 ms apart, the second one confirms


def test_only_successful_send_moves_plant():
    rig = armed()
    r, c, p, A = rig.r, rig.c, rig.p, rig.armed_at
    c.now = A + 1 * MS
    r.authority.on_command(motion(rig.b, c.now), c.now)
    frame = r.authority.next_send(c.now)
    c.now = A + 11 * MS
    p.recv()
    assert p.pose['x'] == 0
    assert r.send_candidate(frame)
    rig.step()
    assert p.pose['x'] == pytest.approx(.0015, abs=1e-8)
    assert p.pose['yaw'] == pytest.approx(.0007, abs=3e-6)
    sends = rig.sends()
    assert len(sends) == 1 and sends[0]['at_ns'] == A + 11 * MS
    assert sends[0]['permit']['message']['valid_until_ns'] == str(A + 201 * MS)
    r.close()


@pytest.mark.parametrize('v,w', [(.15, .07), (0., .3), (.2, -.6)], ids=['arc', 'spin_in_place', 'profile_limits'])
def test_differential_round_trip(v, w):
    x, yaw = v / w * math.sin(w * .01), w * .01       # 10 ms on the arc (w is never 0 here)
    rig = armed()
    c, p = rig.c, rig.p
    c.now = rig.armed_at + 1 * MS
    rig.r.on_event('cmd_vel', motion(rig.b, c.now, v, w))
    assert rig.state() == 'armed'
    assert ag.decode_motion_cmd(bytes.fromhex(rig.sends()[-1]['data_hex'])) == (v, w)
    rig.step()
    assert p.pose['x'] == pytest.approx(x, abs=1e-12)
    assert p.pose['yaw'] == pytest.approx(yaw, abs=1e-12)
    assert rig.truth[-1]['simulated'] is True and rig.truth[-1]['source_timestamp']['clock_domain'] == 'boot'


def test_reverse_needs_a_reverse_limit():
    """The profile sets no max_reverse (0, no reversing): a reverse command disarms; with a limit it drives."""
    rig = armed()
    rig.c.now = rig.armed_at + 1 * MS
    rig.r.on_event('cmd_vel', motion(rig.b, rig.c.now, -.1, 0.))
    assert rig.state() == 'disarmed' and not rig.sends()
    rig = armed(max_reverse=.2)
    rig.c.now = rig.armed_at + 1 * MS
    rig.r.on_event('cmd_vel', motion(rig.b, rig.c.now, -.1, 0.))
    rig.step()
    assert rig.p.pose['x'] == pytest.approx(-.001, abs=1e-8)


@pytest.mark.parametrize('v,w', [(.15, .61), (.21, 0.)], ids=['over_angular', 'over_speed'])
def test_over_limit_command_is_rejected_by_real_authority(v, w):
    rig = armed()
    rig.c.now = rig.armed_at + 1 * MS
    rig.r.on_event('cmd_vel', motion(rig.b, rig.c.now, v, w))
    assert rig.state() == 'disarmed'
    assert not rig.sends()
    rig.r.close()


def test_idle_does_not_renew_permit():
    rig = armed()
    r, c, p, A = rig.r, rig.c, rig.p, rig.armed_at
    c.now = A + 1 * MS
    r.on_event('cmd_vel', motion(rig.b, c.now))
    c.now = A + 11 * MS
    r.on_event('cmd_vel', message(rig.b, 'idle_zero'))
    position = copy.deepcopy(p.pose)
    rig.step()
    assert p.pose == position
    assert len(rig.sends()) == 1
    rig.run_until(T0 + 1500 * MS)                     # the health pulse expires
    assert rig.state() == 'disarmed'
    r.close()


def test_tick_gap_invalidates_without_extrapolating_forever():
    rig = armed()
    c, p, A = rig.c, rig.p, rig.armed_at
    c.now = A + 1 * MS
    rig.r.on_event('cmd_vel', motion(rig.b, c.now))
    position = copy.deepcopy(p.pose)
    c.now = A + 550 * MS
    p.recv()
    assert p.pose == position and rig.truth[-1]['valid'] is False
    c.now = A + 560 * MS
    p.recv()
    assert rig.truth[-1]['valid'] is False and p.pose == position
    rig.r.close()


def test_resume_rejects_expired_queued_frame():
    rig = armed()
    r, c, p, A = rig.r, rig.c, rig.p, rig.armed_at
    c.now = A + 1 * MS
    r.authority.on_command(motion(rig.b, c.now), c.now)
    frame = r.authority.next_send(c.now)
    c.now = A + 202 * MS
    assert not r.send_candidate(frame)
    p.recv()
    assert p.pose['x'] == 0 and not rig.sends()
    r.close()


def test_feedback_roles_have_the_tracer_s_sample_rates():
    rig = armed()
    rig.records.clear()
    rig.run_until(rig.armed_at + 400 * MS)
    samples = [e for e in rig.records if e['kind'] == 'sample']
    system = [e for e in samples if e['role'] == 'system']
    linear = [e for e in samples if e['role'] == 'linear_motion']
    assert len(system) == 2 and len(linear) == 20
    assert all(b['at_ns'] > a['at_ns'] for a, b in zip(linear, linear[1:]))
    assert all(t['seq'] == str(i + 1) for i, t in enumerate(rig.truth))
    assert all(v['valid'] for v in rig.feedback()[-20:])
    rig.r.close()


def test_full_cycle_arm_motion_retire_revoke_with_stop_evidence():
    """Arm, drive, retire (stop, stay armed), stop evidence from every role, revoke (disarm); simulated throughout."""
    rig = armed()
    r, c, p, b, A = rig.r, rig.c, rig.p, rig.b, rig.armed_at
    c.now = A + 1 * MS
    r.on_event('cmd_vel', motion(b, c.now, .15, .3))
    rig.run_until(A + 101 * MS)
    assert p.v == .15 and p.yaw_rate == .3 and p.pose['x'] > 0
    moving = rig.feedback()[-1]
    assert moving['valid'] and moving['armed'] and moving['linear_speed_m_s'] == .15
    assert moving['angular_speed_rad_s'] == pytest.approx(.3)               # the synthetic IMU's yaw rate
    retired_at = c.now
    r.on_event('cmd_vel', fence(b, 'retire', 2, 'retire'))
    assert rig.state() == 'armed' and r.authority.authorization()['applied_fence_seq'] == '2'
    assert rig.sends('zero') and p.v == 0 and p.yaw_rate == 0
    rig.run_until(retired_at + 220 * MS)                                    # one 0x211 period and more
    evidence = [v for v in rig.feedback() if v['valid'] and all(
        int(s['source_timestamp']['value_ns']) > retired_at for s in v['sources'].values())]
    assert evidence, 'no snapshot with every role sampled after the stop'
    assert evidence[0]['linear_speed_m_s'] == 0 and evidence[0]['angular_speed_rad_s'] == 0
    assert evidence[0]['armed'] is True
    r.on_event('cmd_vel', fence(b, 'revoke', 3, 'stop-2'))
    assert rig.state() == 'disarmed'
    rig.step()
    after = rig.feedback()[-1]
    assert after['armed'] is False and after['authorization']['state'] == 'disarmed'
    assert all(v['simulated'] is True for v in rig.feedback()) and all(t['simulated'] is True for t in rig.truth)
    moves_after_retire = [e for e in rig.sends() if e['at_ns'] >= retired_at]
    assert moves_after_retire == []
    r.close()


def test_final_heading_disturbance_changes_truth_once():
    rig = armed()
    c, p = rig.c, rig.p
    p.cfg['heading_disturbance'] = dict(goal=[0., 0.], within_m=.1, yaw_delta=.04)
    c.now += 10 * MS
    p.recv()
    assert rig.truth[-1]['pose']['yaw'] == pytest.approx(.04)
    c.now += 10 * MS
    p.recv()
    assert rig.truth[-1]['pose']['yaw'] == pytest.approx(.04)
    assert len([e for e in rig.records if e['kind'] == 'plant_disturbance']) == 1


def test_advancing_clock_samples_are_validated_after_acquisition():
    rig = armed()
    c = rig.c
    c.now = rig.armed_at + 20 * MS
    rig.imu()

    def advance():
        c.now += 1
        return c.now
    c.monotonic_ns = advance
    rig.r.tick()
    assert rig.r._last_measurement['valid'], rig.r._last_measurement


def test_first_acquisition_after_valid_handshake_does_not_count_as_tick_gap():
    from tracer_mini_node.execution.socketcan_time import TimestampMapper
    clock = Clock()
    mapper = TimestampMapper('boot', latency_bound_ns=0, max_bracket_ns=1000, max_segments=128)
    plant = PlantTransport(clock, mapper, plant_config(), lambda v: None, lambda e: None)
    clock.now = 600 * MS
    assert plant.recv() and plant.valid
    clock.now += 501 * MS
    assert plant.recv() == [] and not plant.valid


def test_send_check_to_transport_gap_cannot_carry_motion_past_its_permit():
    # Hunter SE Orin P4A diagnostic 3 (cmd_seq 57): the driver checked the permit, then the transport stamped the
    # frame 20 us after valid_until. The send guard makes the pre-send check require more permit than that gap.
    rig = armed()
    r, c, p = rig.r, rig.c, rig.p
    c.now = rig.armed_at + 1 * MS
    late = motion(rig.b, c.now, valid_ns=30_000)
    r.authority.on_command(late, c.now)
    c.now += 10_000
    original = p.send

    def gap(frame):
        c.now += 20_000
        return original(frame)
    p.send = gap
    frame = r.authority.next_send(c.now)
    if frame is not None:
        r.send_candidate(frame)
    sends = rig.sends()
    assert all(e['at_ns'] < int(e['permit']['message']['valid_until_ns']) for e in sends) and not sends


# Plant options (Hunter SE P4B, design §19.5): bounded acceleration and a rate-limited heading pulse; defaults unchanged.
ACCEL = dict(accel_limits=dict(linear_m_s2=.5, yaw_rate_rad_s2=.5))
PULSE = dict(goal=[0., 0.], within_m=.1, yaw_delta=.04, duration_ns=800 * MS)


def drive(p, c, until_ns, step=10 * MS):
    while c.now < until_ns:
        c.now += step
        p.recv()


def send_motion(rig, v, w):
    r, c = rig.r, rig.c
    c.now = rig.armed_at + 1 * MS
    r.authority.on_command(motion(rig.b, c.now, v, w), c.now)
    frame = r.authority.next_send(c.now)
    c.now = rig.armed_at + 11 * MS
    assert r.send_candidate(frame)
    return c.now


def test_linear_step_is_rate_limited():
    rig = armed(ACCEL)
    p, c = rig.p, rig.c
    t = send_motion(rig, .15, 0.)
    drive(p, c, t + 150 * MS)
    assert p.v == pytest.approx(.075, abs=1e-9)
    drive(p, c, t + 310 * MS)
    assert p.v == pytest.approx(.15, abs=1e-12)
    rates = [(b2['v'] - b1['v']) / ((int(b2['source_timestamp']['value_ns']) - int(b1['source_timestamp']['value_ns'])) * 1e-9)
             for b1, b2 in zip(rig.truth, rig.truth[1:])]
    assert max(abs(x) for x in rates) <= .5 + 1e-9


def test_yaw_rate_step_is_rate_limited_in_place():
    """A differential base turns in place: the yaw rate ramps to the commanded w with v at 0."""
    rig = armed(ACCEL)
    p, c = rig.p, rig.c
    t = send_motion(rig, 0., .3)
    drive(p, c, t + 300 * MS)
    assert p.v == 0 and p.yaw_rate == pytest.approx(.15, abs=1e-9)
    drive(p, c, t + 610 * MS)
    assert p.yaw_rate == pytest.approx(.3, abs=1e-12) and p.pose['x'] == 0 and p.pose['yaw'] > 0


def test_truth_accel_matches_velocity_change():
    rig = armed(ACCEL)
    p, c = rig.p, rig.c
    t = send_motion(rig, .15, .07)
    drive(p, c, t + 400 * MS)
    moving = [x for x in rig.truth if x['v']]
    assert len(moving) > 20
    for t1, t2 in zip(rig.truth, rig.truth[1:]):
        dt = (int(t2['source_timestamp']['value_ns']) - int(t1['source_timestamp']['value_ns'])) * 1e-9
        assert t2['accel']['linear_m_s2'] == pytest.approx((t2['v'] - t1['v']) / dt, abs=1e-9)
        assert t2['accel']['yaw_rad_s2'] == pytest.approx((t2['yaw_rate'] - t1['yaw_rate']) / dt, abs=1e-9)
        assert abs(t2['accel']['yaw_rad_s2']) <= .5 + 1e-9


def test_heading_pulse_integrates_to_yaw_delta():
    rig = armed(dict(ACCEL, heading_pulse=PULSE))
    p, c = rig.p, rig.c
    frames, start = [], c.now
    while c.now < start + 1000 * MS:
        c.now += 10 * MS
        frames += p.recv()
    assert p.pose['yaw'] == pytest.approx(.04, abs=1e-9)
    assert max(t['yaw_rate'] for t in rig.truth) == pytest.approx(.1, abs=2e-3)
    assert max(abs(t['accel']['yaw_rad_s2']) for t in rig.truth) <= .5
    # wheel odometry (the motion-state frame) does not see the disturbance; the IMU truth does
    assert all(ag.decode_motion_state(f.data)['w'] == 0 for f in frames if f.can_id == ag.MOTION_STATE_ID)
    assert [e['kind'] for e in rig.records].count('plant_disturbance') == 1


def test_defaults_unchanged_without_options():
    rig = armed()
    p, c = rig.p, rig.c
    send_motion(rig, .15, 0.)
    assert p.v == .15
    c.now += 10 * MS
    p.recv()
    assert 'accel' not in rig.truth[-1]


@pytest.mark.parametrize('options', [
    dict(ACCEL, heading_pulse=dict(PULSE, duration_ns=400 * MS)),          # 2*pi*.04/.4^2 = 1.57 rad/s^2 > .5
    dict(heading_pulse=PULSE),                                            # a pulse needs the acceleration bound
    dict(ACCEL, heading_pulse=PULSE, heading_disturbance=dict(goal=[0., 0.], within_m=.1, yaw_delta=.04)),
    dict(accel_limits=dict(linear_m_s2=0., yaw_rate_rad_s2=.5)),
    dict(wheelbase=.55),                                                  # Ackermann geometry on a differential plant
    dict(simulated=False),
])
def test_invalid_plant_options_are_refused(options):
    with pytest.raises(ValueError):
        PlantTransport(Clock(), None, dict(plant_config(), **options), lambda t: None, lambda r: None)


@pytest.mark.parametrize('kinematics', [None, 'ackermann', 'Differential'])
def test_the_plant_is_a_differential_base_by_name(kinematics):
    """Dora Nav's graph names a differential plant `kinematics: differential` (README "Package robots"); this plant
    refuses any other value and a config without it, so it never runs a fixture written for another base."""
    cfg = dict(plant_config(), kinematics=kinematics)
    if kinematics is None:
        del cfg['kinematics']
    with pytest.raises(ValueError, match='differential'):
        PlantTransport(Clock(), None, cfg, lambda t: None, lambda r: None)

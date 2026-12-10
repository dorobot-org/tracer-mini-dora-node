from dataclasses import replace
import pytest

from tracer_mini_node.execution.source_time import SourceTime, U64_MAX
from tracer_mini_node.execution.observations import Observation, ROLES
from tracer_mini_node.execution.feedback import FeedbackConfig, FeedbackCollector, SourcePolicy


def config(**changes):
    args = dict(robot_id='tracer', resource='base', boot_id='boot-test', driver_instance='driver-1',
                backend_instance='backend-1', gate_instance='gate-1', source_id='chassis', simulated=True,
                sources={r: SourcePolicy(r, r+'-1', 100, 30, 0) for r in ROLES}, queue_capacity=8)
    args.update(changes)
    return FeedbackConfig(**args)


def observation(role, seq=1, time=100, **changes):
    values = {'system': dict(vehicle_state=0, control_mode=1, error_code=0, battery_v=26.5),
              'linear_motion': dict(linear_m_s=0.), 'yaw_motion': dict(yaw_rad_s=0.)}[role]
    values.update(changes.pop('values', {}))
    args = dict(role=role, source_id=role, source_instance=role+'-1', seq=seq,
                stamp=SourceTime('boot-test', time, 0), simulated=True, values=values)
    args.update(changes)
    return Observation(**args)


def ready(**changes):
    c = FeedbackCollector(config(**changes))
    for role in ROLES:
        c.observe(observation(role), now_ns=100)
    return c


def test_republication_does_not_create_observations():
    c = ready()
    first = c.drain()[-1]
    assert first['execution']['valid'] is True
    assert first['local_reset_ready'] is False and first['armed'] is False
    for role in ROLES:
        c.observe(observation(role), now_ns=101)
    c.tick(101)
    assert c.drain() == []


@pytest.mark.parametrize('frozen', ROLES)
def test_system_freeze_not_hidden_by_motion(frozen):
    c = ready()
    c.drain()
    for seq, t in enumerate(range(120, 221, 20), 2):
        for role in ROLES:
            if role != frozen:
                c.observe(observation(role, seq, t), now_ns=t)
        result = c.drain()[-1]
    assert not result['execution']['valid']
    assert not result['execution']['sources'][frozen]['valid']


def test_moving_sample_not_coalesced():
    c = ready()
    c.drain()
    for seq, value in enumerate([0., .4, 0.], 2):
        c.observe(observation('linear_motion', seq, 100+seq, values={'linear_m_s': value}), now_ns=100+seq)
    assert [s['linear_speed_m_s'] for s in c.drain()] == [0., .4, 0.]


def test_gap_invalidates_coverage():
    c = ready()
    c.drain()
    c.observe(observation('linear_motion', 3, 101), now_ns=101)
    result = c.drain()[-1]
    assert not result['execution']['valid'] and result['execution']['reason'] == 'coverage_lost'
    for role, seq in [('system', 2), ('yaw_motion', 2), ('linear_motion', 4)]:
        c.observe(observation(role, seq, 102), now_ns=102)
    assert c.drain()[-1]['execution']['valid']


def test_conflicting_duplicate_is_invalid():
    c = ready()
    c.drain()
    c.observe(observation('linear_motion', values={'linear_m_s': .4}), now_ns=101)
    result = c.drain()[-1]
    assert not result['execution']['valid'] and result['execution']['reason'] == 'observation_conflict'


def test_fault_precedes_dedup():
    c = ready()
    c.drain()
    c.observe(observation('system', values={'control_mode': 2}), now_ns=101)
    result = c.drain()[-1]
    assert not result['fault_clear'] and not result['execution']['valid']


def test_fault_does_not_erase_valid_measurement():
    c = ready()
    c.drain()
    c.observe(observation('system', 2, 101, values={'error_code': 2}), now_ns=101)
    result = c.drain()[-1]
    assert result['execution']['valid'] and not result['fault_clear'] and not result['local_reset_ready']


def test_timer_detects_silence():
    c = ready()
    c.drain()
    c.tick(201)
    assert not c.drain()[-1]['execution']['valid']
    c.tick(202)
    assert c.drain() == []


def test_overflow_is_visible():
    c = ready(queue_capacity=3)
    c.observe(observation('linear_motion', 2, 101), now_ns=101)
    c.observe(observation('linear_motion', 3, 102), now_ns=102)
    out = c.drain()
    assert all(not s['execution']['valid'] for s in out)
    assert any(s['execution']['reason'] == 'queue_overflow' for s in out)
    for role, seq in [('system', 2), ('yaw_motion', 2), ('linear_motion', 4)]:
        c.observe(observation(role, seq, 103), now_ns=103)
        last = c.drain()[-1]
    assert last['execution']['valid']


def test_snapshot_has_no_mutable_aliases():
    c = ready()
    packet = c.drain()[-1]
    packet['execution']['sources']['system']['seq'] = 999
    c.observe(observation('linear_motion', 2, 101), now_ns=101)
    assert c.drain()[-1]['execution']['sources']['system']['seq'] == 1


@pytest.mark.parametrize('change', [dict(simulated=False), dict(source_instance='restarted'),
                                  dict(source_id='wrong'), dict(stamp=SourceTime('wrong', 101, 0))])
def test_mode_and_binding_mismatch(change):
    c = ready()
    c.drain()
    c.observe(observation('yaw_motion', 2, 101, **change), now_ns=101)
    assert not c.drain()[-1]['execution']['valid']


def test_missing_yaw_is_not_zero():
    c = FeedbackCollector(config())
    c.observe(observation('system'), now_ns=100)
    c.observe(observation('linear_motion'), now_ns=100)
    result = c.drain()[-1]
    assert 'angular_speed_rad_s' not in result and not result['execution']['valid']


def test_hardware_and_unbound_feedback_never_valid():
    for cfg in [config(simulated=False), config(backend_instance=None, gate_instance=None)]:
        c = FeedbackCollector(cfg)
        for role in ROLES:
            c.observe(observation(role, simulated=cfg.simulated), now_ns=100)
        assert not c.drain()[-1]['execution']['valid']


def test_backward_clock_and_sequence_exhaustion_latch():
    c = ready()
    c.drain()
    c.tick(99)
    assert not c.drain()[-1]['execution']['valid']
    for role in ROLES:
        c.observe(observation(role, 2, 101), now_ns=101)
    assert not c.drain()[-1]['execution']['valid']
    c = ready()
    c.drain()
    c.observe(observation('linear_motion', U64_MAX, 101), now_ns=101)
    assert not c.drain()[-1]['execution']['valid']


def test_future_unknown_time_and_gap_are_invalid():
    for stamp in [None, SourceTime('boot-test', 200, 0), SourceTime('boot-test', 99, 0)]:
        c = ready()
        c.drain()
        c.observe(observation('linear_motion', 2, stamp=stamp), now_ns=101)
        assert not c.drain()[-1]['execution']['valid']
    c = ready()
    c.drain()
    c.observe(observation('linear_motion', 2, 140), now_ns=140)
    assert not c.drain()[-1]['execution']['valid']


def test_config_is_strict_and_immutable():
    for change in [dict(simulated=1), dict(queue_capacity=0), dict(sources={})]:
        with pytest.raises(ValueError):
            config(**change)
    for age, error in [(True, 0), (0, 0), (100, -1), (100, float('nan'))]:
        with pytest.raises(ValueError):
            SourcePolicy('a', 'b', age, 30, error)
    cfg = config()
    with pytest.raises(TypeError):
        cfg.sources['system'] = cfg.sources['yaw_motion']


def test_invalid_newer_fault_cannot_be_cleared_by_delayed_healthy_state():
    c = ready()
    c.drain()
    c.observe(observation('system', 3, stamp=None, values={'error_code': 2}), now_ns=101)
    c.drain()
    c.observe(observation('system', 2, 102), now_ns=102)
    for role in ('linear_motion', 'yaw_motion'):
        c.observe(observation(role, 2, 102), now_ns=102)
    result = c.drain()[-1]
    assert not result['fault_clear']
    assert not result['execution']['valid']


def test_invalid_newer_measurement_cannot_be_replaced_by_lower_sequence():
    c = ready()
    c.drain()
    c.observe(observation('linear_motion', 3, stamp=None, values={'linear_m_s': .4}), now_ns=101)
    c.drain()
    for role in ROLES:
        c.observe(observation(role, 2, 102), now_ns=102)
    assert not c.drain()[-1]['execution']['valid']


def test_duplicate_imu_changes_in_non_yaw_axis_are_detected():
    from tracer_mini_node.execution.observations import decode_imu
    from tests.test_execution_observations import IDENTITY, imu_payload
    c = FeedbackCollector(config())
    for role in ('system', 'linear_motion'):
        c.observe(observation(role), now_ns=100)
    p = imu_payload(source_id='yaw_motion', source_instance='yaw_motion-1',
                    source_timestamp=SourceTime('boot-test', 100, 0).to_dict(),
                    angular_velocity=dict(x=0., y=0., z=0.))
    c.observe(decode_imu(p, base_rotation=IDENTITY, expected_frame='imu'), now_ns=100)
    assert c.drain()[-1]['execution']['valid']
    p['angular_velocity']['x'] = .9
    c.observe(decode_imu(p, base_rotation=IDENTITY, expected_frame='imu'), now_ns=101)
    packets = c.drain()
    assert packets and not packets[-1]['execution']['valid']
    assert packets[-1]['execution']['reason'] == 'observation_conflict'

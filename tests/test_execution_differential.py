"""The Tracer Mini's own /2 rules: differential-drive command limits, the 0x111 layout, remote control (mode 3)
and no steering. The rest of the /2 stack is Hunter SE 61dfbc7's, tested by the test_execution_*.py files."""
import math
import struct

import pytest

from tracer_mini_node.client import agilex_v2 as ag
from tracer_mini_node.execution.authority import DifferentialLimits, DriverAuthority
from tracer_mini_node.execution.observations import Observation, decode_can

from .test_execution_authority import actor, arm, config, feedback, motion, prepare


def drive(vx, wz, **overrides):
    """An armed authority (max_v .4, max_reverse .2, max_angular .5) given one motion command."""
    d = actor(**overrides)
    arm(d)
    d.on_command(dict(motion(1), vx=vx, wz=wz), 12)
    return d


def sent_motion(d, now=12):
    f = d.next_send(now)
    assert f is not None and f.can_id == ag.MOTION_CMD_ID
    return f


def test_spin_in_place_allowed():
    d = drive(0., .3)
    assert d.authorization()['state'] == 'armed'
    assert ag.decode_motion_cmd(sent_motion(d).data) == (0.0, .3)


@pytest.mark.parametrize('vx,ok', [(-.2, True), (-.25, False), (.4, True), (.41, False)])
def test_reverse_and_forward_limits(vx, ok):
    d = drive(vx, 0.)
    if ok:
        assert d.authorization()['state'] == 'armed'
        assert ag.decode_motion_cmd(sent_motion(d).data)[0] == pytest.approx(vx)
    else:
        assert d.authorization()['state'] == 'disarmed' and d.reason == 'invalid_command'


@pytest.mark.parametrize('wz,ok', [(.5, True), (-.5, True), (.51, False), (-.51, False)])
def test_angular_limit(wz, ok):
    d = drive(.1, wz)
    assert (d.authorization()['state'] == 'armed') is ok


def test_motion_frame_layout():
    """0x111: linear mm/s in bytes 0-1, angular 0.001 rad/s in bytes 2-3, lateral and steering 0."""
    assert sent_motion(drive(.15, -.2)).data == struct.pack('>hhhh', 150, -200, 0, 0)


@pytest.mark.parametrize('vx,wz', [(math.nan, 0.), (0., math.nan), (math.inf, 0.), (0., -math.inf)])
def test_limits_refuse_non_finite(vx, wz):
    limits = DifferentialLimits(max_v=.4, max_reverse=.2, max_angular=.5, min_battery_v=22.)
    with pytest.raises(ValueError, match='kinematic limits'):
        limits.check_motion(vx, wz)


def test_rc_mode_3_is_unhealthy():
    """The Tracer Mini reports its remote taking over as control_mode 3: an armed driver disarms, and no rearm."""
    d = actor()
    arm(d)
    d.on_feedback(feedback(3, 12, ag.CONTROL_RC), 12)
    assert d.authorization()['state'] == 'disarmed'
    d = actor()
    d.on_feedback(feedback(2, 6, ag.CONTROL_RC), 6)
    d.on_arm(prepare(), 10)
    assert d.authorization()['state'] == 'disarmed'
    f = d.next_send(10)
    assert f is None or f.can_id != ag.CTRL_MODE_ID


@pytest.mark.parametrize('key', ['wheelbase', 'max_steering_angle', 'track_width', 'max_inner_steer'])
def test_ackermann_geometry_refused(key):
    with pytest.raises(ValueError, match='Ackermann geometry on a differential robot'):
        DriverAuthority(config(**{key: .5}), 'driver', lambda: 0)


@pytest.mark.parametrize('key', ['max_v', 'max_reverse', 'max_angular', 'min_battery_v'])
def test_differential_limits_required(key):
    c = config()
    c.pop(key)
    with pytest.raises(ValueError, match='finite limit required: ' + key):
        DriverAuthority(c, 'driver', lambda: 0)


@pytest.mark.parametrize('key,value', [('max_v', 0.), ('max_angular', 0.), ('min_battery_v', 0.), ('max_reverse', -.1),
                                       ('max_reverse', math.inf), ('max_v', True)])
def test_differential_limits_refused(key, value):
    with pytest.raises(ValueError, match='finite limit required: ' + key):
        DriverAuthority(config(**{key: value}), 'driver', lambda: 0)


def test_zero_max_reverse_means_no_reversing():
    """Dora Nav's kinematics.max_reverse defaults to 0 (no reversing): the Tracer Mini profile does not set it."""
    assert drive(-.01, 0., max_reverse=0.).authorization()['state'] == 'disarmed'
    d = drive(0., .3, max_reverse=0.)
    assert d.authorization()['state'] == 'armed'
    assert ag.decode_motion_cmd(sent_motion(d).data) == (0.0, .3)


def test_profile_limits_are_accepted():
    """robots/agilex_tracer_mini: max_linear 0.2, max_angular 0.6, rotate in place at max_angular."""
    d = drive(0., .6, max_v=.2, max_angular=.6)
    assert d.authorization()['state'] == 'armed'
    assert ag.decode_motion_cmd(sent_motion(d).data) == (0.0, .6)


def test_motion_state_has_no_steering():
    obs = decode_can(can_id=ag.MOTION_STATE_ID, flags=0, data=struct.pack('>hhhh', -200, 300, 0, 312),
                     source_id='chassis', source_instance='i', seq=1, stamp=None, simulated=True)
    assert dict(obs.values) == {'v': -.2, 'w': .3, 'linear_m_s': -.2}
    with pytest.raises(ValueError, match='invalid measurement fields'):
        Observation('linear_motion', 'chassis', 'i', 1, None, True, dict(linear_m_s=0., steer=.1))


def test_runtime_names_its_driver_instance_tracer(monkeypatch):
    from .test_execution_runtime import runtime
    r, _clock, _transport, _out = runtime(monkeypatch)
    assert r.driver_instance.startswith('tracer-') and len(r.driver_instance) == len('tracer-') + 32


def test_hardware_refusal_names_the_tracer(monkeypatch):
    from tracer_mini_node.execution import runtime as module
    from .test_execution_runtime import config as runtime_config
    cfg = runtime_config()
    cfg['authority']['simulated'] = False
    with pytest.raises(ValueError, match='^Tracer Mini /2 hardware evidence and local confirmation are not admitted$'):
        module.run_node(cfg)

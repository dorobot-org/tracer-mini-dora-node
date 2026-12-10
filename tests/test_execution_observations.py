import math
import pytest

from tracer_mini_node.client import agilex_v2 as ag
from tracer_mini_node.execution.source_time import SourceTime
from tracer_mini_node.execution.observations import Observation, decode_can, decode_imu

IDENTITY = ((1., 0., 0.), (0., 1., 0.), (0., 0., 1.))
STAMP = SourceTime('boot', 100, 0)


def can(cid=0x211, data=bytes.fromhex('0000010900000050'), **kwargs):
    args = dict(can_id=cid, data=data, flags=0, source_id='sensor', source_instance='instance',
                seq=1, stamp=STAMP, simulated=True)
    args.update(kwargs)
    return decode_can(**args)


def imu_payload(**changes):
    p = dict(source_id='imu', source_instance='imu-1', seq=1, source_timestamp=STAMP.to_dict(),
             simulated=True, valid=True, frame='imu', angular_velocity=dict(x=1., y=2., z=3.),
             angular_velocity_unit='rad/s')
    p.update(changes)
    return p


def test_known_can_bytes():
    system = can()
    assert system.values['battery_v'] == 26.5 and system.values['count'] == 80
    motion = can(0x221, bytes.fromhex('0000000000000138'))
    assert 'steer' not in motion.values and motion.values['w'] == 0  # the Tracer has no steering


def test_negative_speed_preserved():
    obs = can(0x221, ag.encode_motion_state(-.2, 0))
    assert obs.values['linear_m_s'] == -.2


@pytest.mark.parametrize('updates', [dict(flags=1 << 31), dict(flags=1 << 30), dict(flags=1 << 29),
                                    dict(flags=True), dict(flags=1), dict(data=b'1234567'),
                                    dict(data=b'123456789'), dict(can_id=-1), dict(can_id=0x800)])
def test_flags_and_exact_dlc(updates):
    with pytest.raises(ValueError):
        can(**updates)
    assert can(0x311, bytes(8)) is None


def test_raw_w_cannot_replace_imu():
    obs = can(0x221, ag.encode_motion_state(0, .5))
    assert obs.role == 'linear_motion' and obs.values['w'] == .5
    assert 'yaw_rad_s' not in obs.values


def test_imu_rotates_measured_axis():
    rotation = ((1., 0., 0.), (0., 0., -1.), (0., 1., 0.))
    obs = decode_imu(imu_payload(), base_rotation=rotation, expected_frame='imu')
    assert obs.role == 'yaw_motion' and obs.values['yaw_rad_s'] == 2.


@pytest.mark.parametrize('changes', [dict(frame='map'), dict(angular_velocity_unit='deg/s'),
                                    dict(valid=1), dict(valid=False), dict(simulated='true'),
                                    dict(seq=True), dict(angular_velocity=dict(x=0, y=0, z=math.nan)),
                                    dict(action='arm'), dict(source_timestamp=dict(STAMP.to_dict(), extra=1))])
def test_bad_imu_input_rejected(changes):
    with pytest.raises(ValueError):
        decode_imu(imu_payload(**changes), base_rotation=IDENTITY, expected_frame='imu')


@pytest.mark.parametrize('rotation', [((1, 0, 0), (0, 2, 0), (0, 0, 1)),
                                     ((1, 0, 0), (0, 1, 0), (0, 0, -1)), ((1, 0),),
                                     ((True, 0, 0), (0, 1, 0), (0, 0, 1))])
def test_bad_rotation_rejected(rotation):
    with pytest.raises(ValueError):
        decode_imu(imu_payload(), base_rotation=rotation, expected_frame='imu')


def test_observation_metadata_is_strict():
    for changes in [dict(seq=True), dict(seq=0), dict(simulated=1), dict(source_id=''), dict(stamp={})]:
        with pytest.raises(ValueError):
            can(**changes)
    p = imu_payload()
    del p['simulated']
    with pytest.raises(ValueError):
        decode_imu(p, base_rotation=IDENTITY, expected_frame='imu')
    values = {'linear_m_s': .1}
    obs = Observation('linear_motion', 's', 'i', 1, STAMP, True, values)
    values['linear_m_s'] = .4
    assert obs.values['linear_m_s'] == .1
    with pytest.raises(TypeError):
        obs.values['linear_m_s'] = .8
    assert can(stamp=None).stamp is None


def test_contradictory_raw_and_normalized_speed_is_rejected():
    with pytest.raises(ValueError):
        Observation('linear_motion', 's', 'i', 1, STAMP, True, {'v': .4, 'linear_m_s': 0.})

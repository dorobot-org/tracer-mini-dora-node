"""Strict observation decoders. No device access and no authorization logic.

From agilex-hunter-dora-node 61dfbc7 (agilex_hunter_node/execution/observations.py), without the Hunter's steering field.
"""
import math
from dataclasses import dataclass
from types import MappingProxyType
from typing import Mapping

from ..client import agilex_v2 as ag
from .source_time import SourceTime, identifier, uint

ROLES = ('system', 'linear_motion', 'yaw_motion')


def number(value) -> float:
    if type(value) not in (int, float):
        raise ValueError('finite number required')
    try:
        result = float(value)
    except (OverflowError, ValueError) as exc:
        raise ValueError('finite number required') from exc
    if not math.isfinite(result):
        raise ValueError('finite number required')
    return result


def fields(value, expected) -> None:
    if not isinstance(value, Mapping) or set(value) != set(expected):
        raise ValueError(f'expected fields: {sorted(expected)}')


def source_time(value) -> SourceTime | None:
    if value is None:
        return None
    fields(value, ('clock_domain', 'value_ns', 'uncertainty_ns'))
    return SourceTime(**value)


@dataclass(frozen=True)
class Observation:
    role: str
    source_id: str
    source_instance: str
    seq: int
    stamp: SourceTime | None
    simulated: bool
    values: Mapping[str, object]

    def __post_init__(self):
        if self.role not in ROLES:
            raise ValueError('unknown observation role')
        identifier(self.source_id)
        identifier(self.source_instance)
        if uint(self.seq) == 0:
            raise ValueError('positive observation sequence required')
        if self.stamp is not None and not isinstance(self.stamp, SourceTime):
            raise ValueError('SourceTime required')
        if type(self.simulated) is not bool or not isinstance(self.values, Mapping):
            raise ValueError('explicit simulation and measurement values required')
        required = {'system': {'vehicle_state', 'control_mode', 'battery_v', 'error_code'},
                    'linear_motion': {'linear_m_s'}, 'yaw_motion': {'yaw_rad_s'}}[self.role]
        optional = {'system': {'count'}, 'linear_motion': {'v', 'w'},
                    'yaw_motion': {'imu_x_rad_s', 'imu_y_rad_s', 'imu_z_rad_s'}}[self.role]
        if not required <= set(self.values) <= required | optional:
            raise ValueError('invalid measurement fields')
        values = dict(self.values)
        for key, value in values.items():
            number(value)
            if key in {'vehicle_state', 'control_mode', 'error_code', 'count'}:
                uint(value, key)
        if self.role == 'linear_motion' and 'v' in values and values['v'] != values['linear_m_s']:
            raise ValueError('raw and normalized linear speed disagree')
        if self.role == 'yaw_motion' and optional.intersection(values) and not optional <= values.keys():
            raise ValueError('complete original IMU vector required')
        object.__setattr__(self, 'values', MappingProxyType(values))


def decode_can(*, can_id: int, flags: int, data: bytes, source_id: str,
               source_instance: str, seq: int, stamp: SourceTime | None,
               simulated: bool) -> Observation | None:
    if type(can_id) is not int or not 0 <= can_id <= 0x7ff or type(flags) is not int or flags != 0:
        raise ValueError('only standard CAN data frames accepted')
    if not isinstance(data, bytes) or len(data) != 8:
        raise ValueError('exactly eight CAN data bytes required')
    if can_id == ag.SYSTEM_STATE_ID:
        role, values = 'system', ag.decode_system_state(data)
    elif can_id == ag.MOTION_STATE_ID:
        role, values = 'linear_motion', ag.decode_motion_state(data)
        values['linear_m_s'] = values['v']
    else:
        return None
    return Observation(role, source_id, source_instance, seq, stamp, simulated, values)


def validate_rotation(rotation) -> tuple:
    try:
        if len(rotation) != 3 or any(len(row) != 3 for row in rotation):
            raise ValueError('3x3 rotation required')
        r = tuple(tuple(number(v) for v in row) for row in rotation)
    except TypeError as exc:
        raise ValueError('3x3 rotation required') from exc
    for i in range(3):
        for j in range(3):
            if not math.isclose(sum(r[i][k] * r[j][k] for k in range(3)), float(i == j), abs_tol=1e-9):
                raise ValueError('orthonormal rotation required')
    det = (r[0][0] * (r[1][1] * r[2][2] - r[1][2] * r[2][1])
           - r[0][1] * (r[1][0] * r[2][2] - r[1][2] * r[2][0])
           + r[0][2] * (r[1][0] * r[2][1] - r[1][1] * r[2][0]))
    if not math.isclose(det, 1., abs_tol=1e-9):
        raise ValueError('right-handed rotation required')
    return r


def decode_imu(payload: Mapping[str, object], *, base_rotation: tuple[tuple[float, float, float], ...],
               expected_frame: str) -> Observation:
    fields(payload, ('source_id', 'source_instance', 'seq', 'source_timestamp', 'simulated', 'valid',
                     'frame', 'angular_velocity', 'angular_velocity_unit'))
    identifier(expected_frame)
    if (payload['valid'] is not True or payload['frame'] != expected_frame
            or payload['angular_velocity_unit'] != 'rad/s'):
        raise ValueError('valid measured rad/s in configured IMU frame required')
    fields(payload['angular_velocity'], ('x', 'y', 'z'))
    r = validate_rotation(base_rotation)
    vector = tuple(number(payload['angular_velocity'][k]) for k in ('x', 'y', 'z'))
    yaw = sum(r[2][k] * vector[k] for k in range(3))
    return Observation('yaw_motion', payload['source_id'], payload['source_instance'], payload['seq'],
                       source_time(payload['source_timestamp']), payload['simulated'],
                       dict(yaw_rad_s=yaw, imu_x_rad_s=vector[0], imu_y_rad_s=vector[1], imu_z_rad_s=vector[2]))

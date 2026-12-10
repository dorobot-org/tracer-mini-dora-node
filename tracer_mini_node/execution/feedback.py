"""Loss-aware, observation-only feedback. Never arms or emits device commands.

From agilex-hunter-dora-node 61dfbc7 (agilex_hunter_node/execution/feedback.py), unchanged.
"""
from .tree import tree_copy
from dataclasses import dataclass
from types import MappingProxyType
from typing import Mapping

from .observations import Observation, ROLES, number
from .source_time import U64_MAX, cover, identifier, uint


@dataclass(frozen=True)
class SourcePolicy:
    source_id: str
    source_instance: str
    max_age_ns: int
    max_gap_ns: int
    error_bound: float

    def __post_init__(self):
        identifier(self.source_id)
        identifier(self.source_instance)
        if not uint(self.max_age_ns) or not uint(self.max_gap_ns) or number(self.error_bound) < 0:
            raise ValueError('positive durations and nonnegative error required')


@dataclass(frozen=True)
class FeedbackConfig:
    robot_id: str
    resource: str
    boot_id: str
    driver_instance: str
    backend_instance: str | None
    gate_instance: str | None
    source_id: str
    simulated: bool
    sources: Mapping[str, SourcePolicy]
    queue_capacity: int

    def __post_init__(self):
        for value in (self.robot_id, self.resource, self.boot_id, self.driver_instance, self.source_id):
            identifier(value)
        for value in (self.backend_instance, self.gate_instance):
            if value is not None:
                identifier(value)
        if type(self.simulated) is not bool or not 0 < uint(self.queue_capacity) <= 65536:
            raise ValueError('explicit simulation and bounded positive capacity required')
        if (not isinstance(self.sources, Mapping) or set(self.sources) != set(ROLES)
                or any(not isinstance(p, SourcePolicy) for p in self.sources.values())):
            raise ValueError('exactly three source policies required')
        if self.sources['system'].error_bound != 0:
            raise ValueError('system error bound must be zero')
        object.__setattr__(self, 'sources', MappingProxyType(dict(self.sources)))


class FeedbackCollector:
    def __init__(self, config: FeedbackConfig):
        if not isinstance(config, FeedbackConfig):
            raise ValueError('FeedbackConfig required')
        self.config = config
        self._latest: dict[str, Observation] = {}
        # Sequence authority includes trusted observations with unusable times.
        # Otherwise a delayed healthy packet can supersede a newer invalid-time fault.
        self._seen: dict[str, Observation] = {}
        self._queue: list[dict] = []
        self._sample_seq = 0
        self._now: int | None = None
        self._last_render: dict | None = None
        self._need: set[str] = set()
        self._bad_roles = set(ROLES)
        self._reason = 'missing_source'
        self._fatal: str | None = None
        self._overflow_pending = False
        self._unsafe_system = False

    def _clock(self, now: int) -> None:
        uint(now)
        if self._now is not None and now < self._now:
            self._fatal = 'clock_regression'
            self._reset(self._fatal)
        else:
            self._now = now

    def _reset(self, reason: str) -> None:
        self._need = set(ROLES)
        self._reason = reason

    def _fresh(self, role: str) -> bool:
        obs = self._latest.get(role)
        t = obs.stamp if obs else None
        return bool(t is not None and t.clock_domain == self.config.boot_id
                    and t.upper <= self._now
                    and self._now - t.lower <= self.config.sources[role].max_age_ns)

    @staticmethod
    def _healthy(obs: Observation) -> bool:
        v = obs.values
        return v['vehicle_state'] == 0 and v['error_code'] == 0 and v['control_mode'] in (0, 1)

    def _refresh(self) -> None:
        bad = {r for r in ROLES if not self._fresh(r)}
        if bad - self._bad_roles:
            self._reset('source_unavailable')
        self._bad_roles = bad

    def observe(self, observation: Observation, *, now_ns: int) -> None:
        self._clock(now_ns)
        if not isinstance(observation, Observation):
            self.invalidate(None, 'malformed_observation', now_ns=now_ns)
            return
        obs = observation
        role, p = obs.role, self.config.sources[obs.role]
        if (obs.source_id, obs.source_instance, obs.simulated) != (p.source_id, p.source_instance, self.config.simulated):
            self._fatal = 'source_binding_mismatch'
            self._reset(self._fatal)
            self._emit()
            return
        if role == 'system' and not self._healthy(obs):
            self._unsafe_system = True
        seen = self._seen.get(role)
        if seen is not None and obs.seq <= seen.seq:
            if obs.seq == seen.seq and obs != seen:
                self._reset('observation_conflict')
            elif obs.seq < seen.seq and (role == 'system' and not self._healthy(obs)
                                            or role != 'system' and any(number(v) != 0 for v in obs.values.values())):
                self._reset('unsafe_old_observation')
            self._refresh()
            self._emit()
            return
        self._seen[role] = obs
        previous = self._latest.get(role)
        if obs.seq == U64_MAX:
            self._fatal = 'source_sequence_exhausted'
        t = obs.stamp
        if (t is None or t.clock_domain != self.config.boot_id or t.upper > self._now
                or self._now - t.lower > p.max_age_ns
                or (previous is not None and previous.stamp is not None and t.lower < previous.stamp.lower)):
            self._reset('source_time_invalid')
            self._emit()
            return
        gap = previous is not None and (obs.seq != previous.seq + 1 or previous.stamp is None
                                       or t.upper - previous.stamp.lower > p.max_gap_ns)
        if gap:
            self._reset('coverage_lost')
        elif not self._overflow_pending:
            self._need.discard(role)
        self._latest[role] = obs
        if role == 'system':
            self._unsafe_system = not self._healthy(obs)
        self._refresh()
        self._emit(force=True)

    def invalidate(self, role: str | None, reason: str, *, now_ns: int) -> None:
        self._clock(now_ns)
        if role is not None and role not in ROLES:
            raise ValueError('unknown invalidation role')
        identifier(reason)
        self._reset(reason)
        if role in (None, 'system'):
            self._unsafe_system = True
        self._emit()

    def tick(self, now_ns: int) -> None:
        self._clock(now_ns)
        self._refresh()
        self._emit()

    def _snapshot(self) -> dict:
        cfg = self.config
        reason = (self._fatal or ('queue_overflow' if self._overflow_pending else None)
                  or (self._reason if self._need else None)
                  or ('missing_or_stale_source' if self._bad_roles else None)
                  or ('hardware_evidence_unverified' if not cfg.simulated else None)
                  or ('unbound' if cfg.backend_instance is None or cfg.gate_instance is None else None))
        valid = reason is None
        sources = {}
        for role, p in cfg.sources.items():
            obs = self._latest.get(role)
            item = dict(source_id=p.source_id, source_instance=p.source_instance,
                        seq=obs.seq if obs else None, valid=self._fresh(role) and role not in self._need)
            if obs:
                item['values'] = dict(obs.values)
                if obs.stamp:
                    item['source_timestamp'] = obs.stamp.to_dict()
            sources[role] = item
        execution = dict(v=2, robot_id=cfg.robot_id, resource=cfg.resource, boot_id=cfg.boot_id,
                         driver_instance=cfg.driver_instance, backend_instance=cfg.backend_instance,
                         gate_instance=cfg.gate_instance, simulated=cfg.simulated, valid=valid,
                         reason=reason or 'observed', sources=sources,
                         authorization=dict(state='disarmed', control_epoch=None, attempt_id=None,
                                            gate_instance=cfg.gate_instance, fence_seq=0),
                         measurement_error=dict(linear_m_s=cfg.sources['linear_motion'].error_bound,
                                                angular_rad_s=cfg.sources['yaw_motion'].error_bound))
        out = dict(armed=False, local_reset_ready=False, source_id=cfg.source_id, simulated=cfg.simulated,
                   valid=valid, fault_clear=self._fresh('system') and not self._unsafe_system,
                   execution=execution)
        for role, field, value_key in [('linear_motion', 'linear_speed_m_s', 'linear_m_s'),
                                       ('yaw_motion', 'angular_speed_rad_s', 'yaw_rad_s')]:
            if role in self._latest:
                out[field] = abs(self._latest[role].values[value_key])
        stamps = [o.stamp for o in self._latest.values() if o.stamp is not None]
        if len(stamps) == len(ROLES):
            try:
                out['source_timestamp'] = cover(stamps).to_dict()
            except ValueError:
                out['valid'] = execution['valid'] = False
                execution['reason'] = 'source_time_unrepresentable'
        return out

    def _emit(self, *, force: bool = False) -> None:
        if self._sample_seq == U64_MAX:
            return  # Last sequence already delivered a permanently invalid snapshot.
        rendered = self._snapshot()
        if not force and rendered == self._last_render:
            return
        changed = False  # _snapshot only reads state; rebuild only after a reset or latch.
        if len(self._queue) >= self.config.queue_capacity:
            self._queue.clear()
            self._overflow_pending = True
            self._reset('queue_overflow')
            changed = True
        if self._sample_seq == U64_MAX - 1:
            self._fatal = 'sample_sequence_exhausted'
            changed = True
        if changed:
            rendered = self._snapshot()
        self._last_render = tree_copy(rendered)
        self._sample_seq += 1
        rendered['execution']['sample_seq'] = self._sample_seq
        self._queue.append(rendered)

    def drain(self) -> list[dict]:
        out, self._queue = self._queue, []
        if self._overflow_pending:
            self._overflow_pending = False
            self._reset('coverage_lost')
        return out


def with_authorization(snapshot: dict, authorization: dict) -> dict:
    """Copy an owned authorization overlay; never change source or measurement evidence.

    Accept the P1 collector shape or the flattened /2 publication shape. Runtime
    owns publication sequence when authorization changes without a new measurement.
    """
    from .wire import encode_message, parse_message
    auth = parse_message('Authorization', encode_message('Authorization', authorization)).value
    result = tree_copy(snapshot)
    target = result['execution'] if 'execution' in result else result
    target['authorization'] = auth
    result['armed'] = auth['state'] == 'armed'
    return result

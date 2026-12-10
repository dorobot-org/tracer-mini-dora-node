"""Integer interval arithmetic; callers supply independently verified clock segments.

From agilex-hunter-dora-node 61dfbc7 (agilex_hunter_node/execution/source_time.py), unchanged.
"""
from dataclasses import dataclass
from typing import Sequence

U64_MAX = (1 << 64) - 1


def uint(value: int, name: str = 'integer') -> int:
    if type(value) is not int or not 0 <= value <= U64_MAX:
        raise ValueError(f'{name} must be a u64')
    return value


def identifier(value: str) -> str:
    if not isinstance(value, str) or not value.strip():
        raise ValueError('nonempty identifier required')
    return value


@dataclass(frozen=True)
class SourceTime:
    clock_domain: str
    value_ns: int
    uncertainty_ns: int

    def __post_init__(self):
        identifier(self.clock_domain)
        uint(self.value_ns)
        uint(self.uncertainty_ns)
        uint(self.lower)
        uint(self.upper)

    @property
    def lower(self) -> int:
        return self.value_ns - self.uncertainty_ns

    @property
    def upper(self) -> int:
        return self.value_ns + self.uncertainty_ns

    def to_dict(self) -> dict:
        return dict(clock_domain=self.clock_domain, value_ns=self.value_ns,
                    uncertainty_ns=self.uncertainty_ns)


def _interval(domain: str, low: int, high: int) -> SourceTime:
    uint(low)
    uint(high)
    if low > high:
        raise ValueError('inverted interval')
    width = high - low
    return SourceTime(domain, low + width // 2, (width + 1) // 2)


def cover(times: Sequence[SourceTime]) -> SourceTime:
    if not times or any(not isinstance(t, SourceTime) for t in times):
        raise ValueError('nonempty SourceTime sequence required')
    domain = times[0].clock_domain
    if any(t.clock_domain != domain for t in times):
        raise ValueError('clock domains differ')
    return _interval(domain, min(t.lower for t in times), max(t.upper for t in times))


@dataclass(frozen=True)
class ClockSegment:
    mapping_id: str
    boot_id: str
    realtime_min_ns: int
    realtime_max_ns: int
    offset_low_ns: int
    offset_high_ns: int

    def __post_init__(self):
        identifier(self.mapping_id)
        identifier(self.boot_id)
        uint(self.realtime_min_ns)
        uint(self.realtime_max_ns)
        if (type(self.offset_low_ns) is not int or type(self.offset_high_ns) is not int
                or self.offset_low_ns > self.offset_high_ns
                or self.realtime_min_ns > self.realtime_max_ns):
            raise ValueError('invalid clock segment bounds')


class ClockMapper:
    def __init__(self):
        self._segments: dict[str, ClockSegment] = {}
        self._invalid: set[str] = set()

    def add_segment(self, segment: ClockSegment) -> None:
        if not isinstance(segment, ClockSegment):
            raise ValueError('ClockSegment required')
        key = segment.mapping_id
        if key in self._invalid or (key in self._segments and self._segments[key] != segment):
            raise ValueError('mapping ID cannot be reused')
        self._segments[key] = segment

    def invalidate(self, mapping_id: str) -> None:
        self._invalid.add(identifier(mapping_id))

    def sample_time(self, realtime_ns: int, *, mapping_id: str,
                    latency_bound_ns: int | None) -> SourceTime | None:
        uint(realtime_ns)
        identifier(mapping_id)
        if latency_bound_ns is None:
            return None
        uint(latency_bound_ns)
        segment = self._segments.get(mapping_id)
        if (segment is None or mapping_id in self._invalid
                or not segment.realtime_min_ns <= realtime_ns <= segment.realtime_max_ns):
            return None
        try:
            return _interval(segment.boot_id,
                             realtime_ns + segment.offset_low_ns - latency_bound_ns,
                             realtime_ns + segment.offset_high_ns)
        except ValueError:
            return None

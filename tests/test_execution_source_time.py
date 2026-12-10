import pytest

from tracer_mini_node.execution.source_time import (
    U64_MAX, ClockMapper, ClockSegment, SourceTime, cover,
)


def test_cover_preserves_oldest_input():
    c = cover([SourceTime('boot-test', 100, 2), SourceTime('boot-test', 120, 3)])
    assert (c.value_ns, c.uncertainty_ns) == (110, 13)
    assert c.lower <= 98 and c.upper >= 123
    assert c.to_dict() == dict(clock_domain='boot-test', value_ns=110, uncertainty_ns=13)


def mapping():
    m = ClockMapper()
    m.add_segment(ClockSegment('m1', 'boot-test', 900, 1100, -100, -90))
    return m


def test_mapping_invalidation_rejects_queued_frame():
    m = mapping()
    t = m.sample_time(1000, mapping_id='m1', latency_bound_ns=20)
    assert (t.lower, t.upper) == (880, 910)
    m.invalidate('m1')
    assert m.sample_time(1000, mapping_id='m1', latency_bound_ns=20) is None
    with pytest.raises(ValueError):
        m.add_segment(ClockSegment('m1', 'boot-test', 900, 1100, -100, -90))


def test_unknown_latency_not_fresh():
    m = mapping()
    for ns, mid, delay in [(1000, 'm1', None), (899, 'm1', 0), (1101, 'm1', 0), (1000, 'unknown', 0)]:
        assert m.sample_time(ns, mapping_id=mid, latency_bound_ns=delay) is None


@pytest.mark.parametrize('value,uncertainty', [(True, 0), (1.0, 0), (1, False), (1, -1),
                                             (-1, 0), (U64_MAX + 1, 0), (0, 1), (U64_MAX, 1)])
def test_strict_ns_boundaries(value, uncertainty):
    with pytest.raises(ValueError):
        SourceTime('boot', value, uncertainty)


def test_cover_rejects_invalid_inputs_and_unrepresentable_envelope():
    for times in [[], [SourceTime('a', 1, 0), SourceTime('b', 1, 0)],
                  [SourceTime('a', 0, 0), SourceTime('a', 1, 0)]]:
        with pytest.raises(ValueError):
            cover(times)


def test_mapping_is_explicit_and_immutable():
    m = mapping()
    m.add_segment(ClockSegment('m1', 'boot-test', 900, 1100, -100, -90))
    with pytest.raises(ValueError):
        m.add_segment(ClockSegment('m1', 'boot-test', 900, 1100, -90, -80))
    m.invalidate('not-yet-added')
    with pytest.raises(ValueError):
        m.add_segment(ClockSegment('not-yet-added', 'boot', 0, 10, 0, 0))
    for args in [('m', '', 0, 1, 0, 0), ('m', 'b', 2, 1, 0, 0),
                 ('m', 'b', 0, 1, 2, 1), ('m', 'b', 0, 1, False, 0)]:
        with pytest.raises(ValueError):
            ClockSegment(*args)


def test_mapping_range_errors_do_not_wrap():
    m = ClockMapper()
    m.add_segment(ClockSegment('m', 'b', 0, U64_MAX, -10, 10))
    assert m.sample_time(1, mapping_id='m', latency_bound_ns=20) is None
    assert m.sample_time(U64_MAX, mapping_id='m', latency_bound_ns=0) is None
    for value in [True, 1.0, -1, U64_MAX + 1]:
        with pytest.raises(ValueError):
            m.sample_time(value, mapping_id='m', latency_bound_ns=0)

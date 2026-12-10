import struct
import pytest
from tracer_mini_node.execution.socketcan_time import TimestampMapper, parse_ancillary


def test_bracket_maps_kernel_time_not_poll_time():
    m=TimestampMapper('boot',latency_bound_ns=2,max_bracket_ns=10,max_segments=4)
    m.observe_bracket(100,1000,102)
    segment=m.observe_bracket(120,1020,122)
    t=m.sample_time(1010,segment)
    assert t.clock_domain=='boot' and t.lower<=108 and t.upper>=112
    assert t.upper<120


def test_rt_clock_step_invalidates_feedback():
    m=TimestampMapper('boot',latency_bound_ns=0,max_bracket_ns=10,max_segments=4)
    m.observe_bracket(100,1000,102);old=m.observe_bracket(120,1020,122)
    generation=m.generation
    m.observe_bracket(140,5000,142)
    assert m.generation>generation
    assert m.sample_time(1010,old) is None


@pytest.mark.parametrize('ancillary', [[],[(1,35,b'bad')],[(1,35,struct.pack('=qq',1,1_000_000_000))],[(1,35,struct.pack('=qq',-1,0))],[(1,35,struct.pack('=qq',2**63-1,0))]])
def test_missing_malformed_overflow_timestamp_invalid(ancillary):
    assert parse_ancillary(ancillary) is None


def test_actual_timespec_and_timeval_bytes():
    assert parse_ancillary([(1,35,struct.pack('=qq',2,3))])==2_000_000_003
    assert parse_ancillary([(1,29,struct.pack('=qq',2,3))])==2_000_003_000


def test_recvmsg_uses_owned_kernel_timestamp_and_never_recv_time():
    from tracer_mini_node.client.can_bus import ExecutionSocketTransport
    from tracer_mini_node.client import agilex_v2 as ag
    class Clock:
        boot_id='boot'
        def monotonic_ns(self):return 200
        def realtime_ns(self):return 1100
    class Sock:
        def __init__(self):self.done=False
        def recvmsg(self,*a):
            if self.done:raise BlockingIOError()
            self.done=True
            return ag.pack_frame(0x221,bytes(8)),[(1,35,struct.pack('=qq',0,1050))],0,None
        def close(self):pass
    m=TimestampMapper('boot',latency_bound_ns=0,max_bracket_ns=10,max_segments=4)
    m.observe_bracket(100,1000,100)
    transport=ExecutionSocketTransport(Sock(),Clock(),m,max_frames=4)
    frames=transport.recv()
    assert len(frames)==1 and frames[0].realtime_ns==1050
    assert m.sample_time(frames[0].realtime_ns,frames[0].mapping_id).value_ns==150

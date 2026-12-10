"""client.can_bus without a CAN interface: receive timestamps (SO_TIMESTAMP) and receive errors."""
import errno
import socket

from tracer_mini_node.client import agilex_v2 as ag
from tracer_mini_node.client import can_bus as cb


def _tv(sec, usec):
    return cb._TIMEVAL.pack(sec, usec)


def test_stamp_age():
    anc = [(socket.SOL_SOCKET, cb.SO_TIMESTAMP, _tv(100, 250000))]
    assert abs(cb.stamp_age(anc, 100.40) - 0.15) < 1e-9
    assert cb.stamp_age(anc, 99.0) == 0.0                       # a clock step back: never negative
    assert cb.stamp_age([], 100.0) == 0.0                       # no timestamp: as received now
    assert cb.stamp_age([(socket.SOL_SOCKET, 99, _tv(1, 0))], 100.0) == 0.0


class FakeSock:
    def __init__(self, items):
        self.items = list(items)

    def recvmsg(self, n, anc):
        if not self.items:
            raise BlockingIOError
        x = self.items.pop(0)
        if isinstance(x, Exception):
            raise x
        return x


def test_drain_stamped_and_errors():
    raw = ag.pack_frame(ag.MOTION_STATE_ID, ag.encode_motion_state(0.1, 0.2))
    s = FakeSock([(raw, [], 0, None), (raw, [(socket.SOL_SOCKET, cb.SO_TIMESTAMP, _tv(0, 0))], 0, None)])
    out = cb.drain_stamped(s)
    assert [(c, d) for c, d, _ in out] == [(ag.MOTION_STATE_ID, ag.encode_motion_state(0.1, 0.2))] * 2
    assert out[0][2] == 0.0 and out[1][2] > 1e9                 # epoch 0: very old
    n = cb.recv_errors.n
    s = FakeSock([(raw, [], 0, None), OSError(errno.ENETDOWN, "Network is down"), (raw, [], 0, None)])
    assert cb.drain(s) == [(ag.MOTION_STATE_ID, ag.encode_motion_state(0.1, 0.2))]   # ends the drain, no raise
    assert cb.recv_errors.n == n + 1


def test_sender_counts_failures():
    class Bad:
        def send(self, b):
            raise OSError(errno.ENOBUFS, "No buffer space available")
    s = cb.Sender(Bad())
    s([(ag.MOTION_CMD_ID, ag.encode_motion_cmd(0, 0))] * 3)
    assert s.failed == 3


class FakeCan:
    def __init__(self, n):
        self.n, self.closed = n, False

    def close(self):
        self.closed = True

    def recvmsg(self, n, anc):
        raise OSError(19, "No such device")


def test_link_reopens_after_an_error_and_while_silent():
    opened, fail = [], {"on": False}

    def open_fn(port):
        if fail["on"]:
            raise OSError(19, "No such device")
        opened.append(FakeCan(len(opened)))
        return opened[-1]
    logs = []
    link = cb.Link("can_usb", open_fn, log=logs.append)
    assert len(opened) == 1
    assert not link.maybe_reopen(1.0, 0.01)                     # healthy and heard: never
    assert not link.maybe_reopen(4.9, None)                     # never heard, but not 5 s since start yet
    assert link.maybe_reopen(5.0, None) and len(opened) == 2 and opened[0].closed
    assert not link.maybe_reopen(9.0, 9.0)                      # silent: every 5 s at most
    assert link.maybe_reopen(10.0, 10.0)
    assert link.drain() == [] and link.broken                   # ENODEV: the adapter went away
    fail["on"] = True
    assert not link.maybe_reopen(11.0, 0.5) and link.broken     # still away: tried, keeps the old socket
    assert not link.maybe_reopen(11.5, 0.5)                     # every retry_s at most
    fail["on"] = False
    assert link.maybe_reopen(12.0, 1.5) and not link.broken and len(opened) == 4
    assert logs and "reopened" in logs[0]

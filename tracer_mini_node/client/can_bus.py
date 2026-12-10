"""SocketCAN transport for the Tracer Mini base (AgileX CAN protocol V2): open a filtered raw socket, drain received
frames (with their age, from the kernel's receive time), send frames counting failures. No dora; usable alone
(client-only scripts, the bench tool).

A receive error (the USB-CAN adapter unplugged or re-enumerated: ENETDOWN, ENODEV, ...) ends that drain and is
counted, never raised: to the node it looks like a silent base (zeros, then base_silent), as for the C++ node. When the
adapter is unplugged the kernel unbinds the socket for good, so Link reopens it (see there)."""
import socket
import struct
import sys
import time

from . import agilex_v2 as ag

DRAIN_MAX = 1000
SO_TIMESTAMP = getattr(socket, "SO_TIMESTAMP", 29)   # Linux SO_TIMESTAMP(_OLD): struct timeval in a cmsg
_TIMEVAL = struct.Struct("@ll")
_ANC_SIZE = socket.CMSG_SPACE(_TIMEVAL.size)


def open_can(port, ids=(ag.SYSTEM_STATE_ID, ag.MOTION_STATE_ID)):
    """A non-blocking raw CAN socket on `port` that receives only `ids` (standard 11-bit ids), with kernel receive
    timestamps when the kernel gives them."""
    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    mask = socket.CAN_EFF_FLAG | socket.CAN_SFF_MASK
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                    b"".join(struct.pack("=II", i, mask) for i in ids))
    try:
        sock.setsockopt(socket.SOL_SOCKET, SO_TIMESTAMP, 1)
    except OSError:
        pass                                         # no timestamps: frames count as received when drained
    sock.bind((port,))
    sock.setblocking(False)
    return sock


class _Errors:
    def __init__(self):
        self.n = 0

    def __call__(self, what, e):
        self.n += 1
        if self.n in (1, 100, 10000):
            print("tracer_mini: CAN %s failed (%d so far): %s" % (what, self.n, e), file=sys.stderr)


recv_errors = _Errors()


def stamp_age(anc, wall_now):
    """Seconds since the kernel received the frame (SO_TIMESTAMP cmsg in `anc`), >= 0; 0 without a timestamp."""
    for level, typ, data in anc:
        if level == socket.SOL_SOCKET and typ == SO_TIMESTAMP and len(data) >= _TIMEVAL.size:
            sec, usec = _TIMEVAL.unpack(data[:_TIMEVAL.size])
            return max(0.0, wall_now - (sec + usec / 1e6))
    return 0.0


def drain_stamped(sock, on_error=None):
    """Every frame waiting on the socket (at most DRAIN_MAX), as (can_id, data, age_s): age_s is how long ago the
    kernel received it (0 when unknown). A receive error ends the drain: counted, and passed to on_error(e)."""
    out = []
    for _ in range(DRAIN_MAX):
        try:
            raw, anc, _flags, _addr = sock.recvmsg(16, _ANC_SIZE)
        except (BlockingIOError, InterruptedError):
            break
        except OSError as e:
            recv_errors("receive", e)
            if on_error is not None:
                on_error(e)
            break
        if len(raw) >= 16:
            cid, data = ag.unpack_frame(raw)
            out.append((cid, data, stamp_age(anc, time.time())))
    return out


def drain(sock):
    """Every frame waiting on the socket (at most DRAIN_MAX), as (can_id, data)."""
    return [(cid, data) for cid, data, _age in drain_stamped(sock)]


class Link:
    """The node's CAN socket, reopened when it may have gone deaf: after a receive error (the adapter unplugged: the
    kernel unbinds the socket and only says so once) at most every retry_s, and while the base has been silent for
    silent_s at most every silent_s (the first time silent_s after start). The node calls maybe_reopen only while
    disarmed, and opening a socket transmits nothing. open_fn(port) -> socket (open_can); the old socket is closed first."""

    def __init__(self, port, open_fn=open_can, retry_s=1.0, silent_s=5.0, log=None):
        self.port, self.open_fn, self.retry_s, self.silent_s = port, open_fn, retry_s, silent_s
        self.log = log or (lambda msg: print(msg, file=sys.stderr))
        self.sock = open_fn(port)
        self.broken = False
        self.reopened = 0
        self._last_try = 0.0          # t is the node's clock, 0 at start

    def drain(self):
        return drain_stamped(self.sock, self._on_error)

    def send(self, raw):
        return self.sock.send(raw)

    def _on_error(self, e):
        self.broken = True

    def maybe_reopen(self, t, base_silent_for):
        """Reopen if due (t, base_silent_for in seconds; base_silent_for None = never heard). True if reopened."""
        period = self.retry_s if self.broken else self.silent_s
        silent = base_silent_for is None or base_silent_for >= self.silent_s
        if not (self.broken or silent) or t - self._last_try < period:
            return False
        self._last_try = t
        try:
            sock = self.open_fn(self.port)
        except OSError as e:
            if self.broken:
                recv_errors("reopen", e)
            return False
        try:
            self.sock.close()
        except OSError:
            pass
        self.sock, self.broken = sock, False
        self.reopened += 1
        if self.reopened in (1, 2, 3, 100) or self.reopened % 1000 == 0:
            self.log("tracer_mini: CAN socket on %s reopened (%d so far)" % (self.port, self.reopened))
        return True

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass


class Sender:
    """send(frames): write each (can_id, data); a failure is counted and reported at the 1st, 100th, 10000th."""

    def __init__(self, sock, tag="tracer_mini"):
        self.sock, self.tag, self.failed = sock, tag, 0

    def __call__(self, frames):
        for cid, data in frames:
            try:
                self.sock.send(ag.pack_frame(cid, data))
            except OSError as e:
                self.failed += 1
                if self.failed in (1, 100, 10000):
                    print("%s: CAN send failed (%d so far): %s" % (self.tag, self.failed, e), file=sys.stderr)


class ExecutionSocketTransport:
    """Injected nonblocking socket only; construction never opens a device.

    The caller configures SO_TIMESTAMPNS and CAN filters before injecting it.
    This adapter is not hardware admission and is not selected by /2 run_node.
    (From agilex-hunter-dora-node 61dfbc7.)
    """
    def __init__(self,sock,clock,mapper,*,max_frames):
        if type(max_frames) is not int or not 0<max_frames<=65536:raise ValueError('bounded receive')
        self.sock,self.clock,self.mapper,self.max_frames=sock,clock,mapper,max_frames

    def recv(self):
        from ..execution.socketcan_time import ReceivedFrame,parse_ancillary
        raw_frames=[]
        for _ in range(self.max_frames+1):
            try:raw,ancillary,flags,_=self.sock.recvmsg(16,128)
            except (BlockingIOError,InterruptedError):break
            if len(raw)!=16:raise ValueError('CAN frame size')
            cid,dlc=struct.unpack_from('=IB',raw)
            if dlc!=8:raise ValueError('CAN frame length')
            raw_frames.append((cid,bytes(raw[8:16]),None if flags else parse_ancillary(ancillary)))
        before=self.clock.monotonic_ns();realtime=self.clock.realtime_ns();after=self.clock.monotonic_ns()
        segment=self.mapper.observe_bracket(before,realtime,after)
        return [ReceivedFrame(cid & 0x7ff,data,stamp,segment,cid & ~0x7ff) for cid,data,stamp in raw_frames]

    def send(self,frame):
        raw=ag.pack_frame(frame.can_id,frame.data)
        if self.sock.send(raw)!=len(raw):raise OSError('incomplete CAN write')

    def close(self):self.sock.close()

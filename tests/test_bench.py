"""tools/tracer_bench.py without a CAN bus: a stand-in socket plays a healthy base, and the jsonl log fails (a full
disk) once the base is moving. Review 2026-11-29 (Codex): the log write in the receive path raised, which broke the
drive loop and then the stop sequence (it polled through the same logging) before any stop frame: the base was left
with a nonzero command and in CAN mode. Now logging never raises and the stop sequence does not depend on it."""
import argparse
import importlib.util
import os
import time

from tracer_mini_node import chassis_node as cn
from tracer_mini_node.client import agilex_v2 as ag

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location("tracer_bench", os.path.join(HERE, "..", "tools", "tracer_bench.py"))
tb = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(tb)


class FakeBase:
    """recvmsg: one 0x211 (CAN mode once 0x421#01 went out) and one 0x221 per drain; send: recorded."""

    def __init__(self):
        self.sent = []
        self.can_mode = False
        self._queue = self._report()

    def _report(self):
        return [ag.pack_frame(ag.SYSTEM_STATE_ID, ag.encode_system_state(0, 1 if self.can_mode else 0, 25.0, 0, 0)),
                ag.pack_frame(ag.MOTION_STATE_ID, ag.encode_motion_state(0.0, 0.0))]

    def recvmsg(self, n, anc):
        if not self._queue:
            self._queue = self._report()            # for the next drain
            raise BlockingIOError
        return self._queue.pop(0), [], 0, None

    def send(self, raw):
        cid, data = ag.unpack_frame(raw)
        self.sent.append((cid, bytes(data)))
        if (cid, bytes(data)) == cn.COMMAND_MODE:
            self.can_mode = True
        return len(raw)


class FullDiskAfterMotion:
    """Writes fine until the first nonzero 0x111 is logged, then every write fails with ENOSPC."""

    def __init__(self):
        self.full = False
        self.lines = 0

    def write(self, line):
        if self.full:
            raise OSError(28, "No space left on device")
        self.lines += 1
        if '"dir": "tx"' in line and '"id": "0x111"' in line and cn.ZERO[1].hex() not in line:
            self.full = True
        return len(line)


def make_bench(log):
    b = tb.Bench.__new__(tb.Bench)
    b.cfg = cn.check_config({"port": "fake", "max_v": 0.10, "max_w": 0.30, "min_battery_v": 22.0})
    b.core = cn.TracerCore(b.cfg)
    b.sock = FakeBase()
    b.send_raw = cn.Sender(b.sock, "tracer_bench")
    b.log = log
    b.log_failed = 0
    b.t0 = time.monotonic()
    b.rpm, b.odo, b.rc = {}, None, None
    return b


def test_full_disk_while_moving_still_stops_the_base(monkeypatch):
    listen = tb.listen
    monkeypatch.setattr(tb, "listen", lambda b, secs: listen(b, min(secs, 0.1)))
    monkeypatch.setattr(tb, "steps", lambda v, w: [("forward", 0.4, v, 0.0), ("zero", 0.2, 0.0, 0.0)])
    log = FullDiskAfterMotion()
    b = make_bench(log)
    a = argparse.Namespace(v=0.05, w=0.2)
    rc = tb.run(b, a)
    assert log.full and b.log_failed > 0
    sent = b.sock.sent
    assert sent[0] == cn.COMMAND_MODE
    moving = [i for i, f in enumerate(sent) if f[0] == ag.MOTION_CMD_ID and f != cn.ZERO]
    assert moving                                              # the base did move
    after = sent[moving[-1] + 1:]
    assert after and after[-1] == cn.STANDBY                   # and was stopped: zeros, then standby
    assert sum(1 for f in after if f == cn.ZERO) >= 20
    assert rc == 0 and b.core.mode == "disarmed"


def test_stop_sends_zeros_and_standby_when_every_log_write_fails():
    class Broken:
        def write(self, line):
            raise ValueError("I/O operation on closed file")
    b = make_bench(Broken())
    t = b.feed()
    b.send(b.core.on_arm(t, {"arm": True}))
    assert b.core.mode == "armed"
    tb.stop(b)
    assert b.sock.sent[0] == cn.COMMAND_MODE and b.sock.sent[-1] == cn.STANDBY
    assert sum(1 for f in b.sock.sent if f == cn.ZERO) >= 20 and b.core.mode == "disarmed"

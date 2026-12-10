"""chassis_node.main() end to end on vcan0 with a stand-in for dora's Node (scripted events, recorded outputs) and a
stand-in base on the same vcan0 (0x211 / 0x221 every 20 ms, follows 0x421). Opt-in, because it puts frames on the
shared vcan0 (a conformance L1 run at the same time would see them): TRACER_VCAN_TESTS=1 python3 -m pytest -q
tests/test_main_vcan.py, when nothing else uses vcan0."""
import json
import os
import socket
import sys
import threading
import time
import types

import numpy as np
import pyarrow as pa
import pytest

from tracer_mini_node import chassis_node as cn
from tracer_mini_node.client import agilex_v2 as ag

pytestmark = pytest.mark.skipif(os.environ.get("TRACER_VCAN_TESTS") != "1" or not os.path.exists("/sys/class/net/vcan0"),
                                reason="opt-in: TRACER_VCAN_TESTS=1 and vcan0 (nothing else on it)")


class Base(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        self.sock.bind(("vcan0",))
        self.sock.settimeout(0.005)
        self.cm, self.got, self.stop, self.silent = 0, [], threading.Event(), False

    def run(self):
        nxt = 0.0
        while not self.stop.is_set():
            try:
                cid, data = ag.unpack_frame(self.sock.recv(16))
                if cid in (ag.MOTION_CMD_ID, ag.CTRL_MODE_ID):
                    self.got.append((time.monotonic(), cid, bytes(data)))
                    if cid == ag.CTRL_MODE_ID:
                        self.cm = data[0]
            except socket.timeout:
                pass
            if time.monotonic() >= nxt and not self.silent:
                nxt = time.monotonic() + 0.02
                self.sock.send(ag.pack_frame(ag.SYSTEM_STATE_ID, ag.encode_system_state(0, self.cm, 26.0, 0, 0)))
                self.sock.send(ag.pack_frame(ag.MOTION_STATE_ID, ag.encode_motion_state(0.0, 0.0)))

    def close(self):
        self.stop.set()
        self.join(1)
        self.sock.close()


def _val(msg):
    return pa.array(np.frombuffer(json.dumps(msg).encode(), np.uint8))


def fake_dora(script, outputs, send_fails=False):
    """script: [(tick index, event)] -- events are yielded right before that tick; ("raise", exc) raises instead."""
    class Node:
        def __iter__(self):
            k = 0
            while True:
                for kk, ev in script:
                    if kk == k:
                        if isinstance(ev, tuple) and ev[0] == "raise":
                            raise ev[1]
                        yield ev
                        if ev.get("type") == "STOP":
                            return
                time.sleep(0.02)
                yield {"type": "INPUT", "id": "tick", "value": _val({})}
                k += 1

        def send_output(self, oid, value):
            if send_fails:
                raise RuntimeError("daemon gone")
            outputs.append((oid, json.loads(bytes(value.to_numpy(zero_copy_only=False)))))
    return types.SimpleNamespace(Node=Node)


def run_main(tmp_path, monkeypatch, script, send_fails=False):
    cfg = tmp_path / "chassis.json"
    cfg.write_text(json.dumps({"port": "vcan0", "max_v": 0.2, "max_w": 0.6}))
    outputs = []
    monkeypatch.setitem(sys.modules, "dora", fake_dora(script, outputs, send_fails))
    base = Base()
    base.start()
    time.sleep(0.1)
    try:
        rc = cn.main(["chassis", str(cfg)])
    finally:
        time.sleep(0.05)
        base.close()
    return rc, base.got, outputs


def inp(iid, msg):
    return {"type": "INPUT", "id": iid, "value": _val(msg)}


def test_arm_drive_stop(tmp_path, monkeypatch):
    script = [(10, inp("arm", {"arm": True})), (12, inp("cmd_vel", {"linear": {"x": 0.1}, "angular": {"z": 0.2}})),
              (20, inp("cmd_vel", {"linear": {"x": 0.1}, "angular": {"z": 0.2}})), (30, {"type": "STOP"})]
    rc, got, outputs = run_main(tmp_path, monkeypatch, script)
    assert rc == 0
    ids = [(cid, d) for _, cid, d in got]
    assert ids[0] == cn.COMMAND_MODE and ids.count(cn.COMMAND_MODE) == 1       # nothing before the arm
    assert (ag.MOTION_CMD_ID, ag.encode_motion_cmd(0.1, 0.2)) in ids
    assert ids[-1] == cn.STANDBY and ids.count(cn.STANDBY) == 1
    tail = ids[ids.index((ag.MOTION_CMD_ID, ag.encode_motion_cmd(0.1, 0.2))):]
    last_cmd = max(i for i, f in enumerate(tail) if f == (ag.MOTION_CMD_ID, ag.encode_motion_cmd(0.1, 0.2)))
    assert all(f == cn.ZERO for f in tail[last_cmd + 1:-1]) and len(tail[last_cmd + 1:-1]) >= 20   # zeros, standby
    states = [m for oid, m in outputs if oid == "state"]
    assert states[0]["armed"] is False and states[0]["reason"] == "boot"
    assert any(s["armed"] for s in states) and states[-1]["armed"] is True     # last state before the stop
    assert [oid for oid, _ in outputs].count("odom") >= 30


def test_send_output_failing_does_not_stop_the_node(tmp_path, monkeypatch):
    script = [(5, inp("arm", {"arm": True})), (7, inp("cmd_vel", {"linear": {"x": 0.1}, "angular": {"z": 0.0}})),
              (12, {"type": "STOP"})]
    rc, got, _ = run_main(tmp_path, monkeypatch, script, send_fails=True)
    ids = [(cid, d) for _, cid, d in got]
    assert rc == 0 and ids[0] == cn.COMMAND_MODE and ids[-1] == cn.STANDBY
    assert (ag.MOTION_CMD_ID, ag.encode_motion_cmd(0.1, 0.0)) in ids


def test_error_outside_an_event_still_stops(tmp_path, monkeypatch):
    script = [(5, inp("arm", {"arm": True})), (7, inp("cmd_vel", {"linear": {"x": 0.1}, "angular": {"z": 0.0}})),
              (10, ("raise", RuntimeError("stream broke")))]
    rc, got, _ = run_main(tmp_path, monkeypatch, script)
    ids = [(cid, d) for _, cid, d in got]
    assert rc == 1 and ids[-1] == cn.STANDBY
    i = max(k for k, f in enumerate(ids) if f == (ag.MOTION_CMD_ID, ag.encode_motion_cmd(0.1, 0.0)))
    assert all(f == cn.ZERO for f in ids[i + 1:-1]) and len(ids[i + 1:-1]) >= 20


def test_bad_inputs_do_not_stop_the_node(tmp_path, monkeypatch):
    script = [(3, inp("cmd_vel", {"linear": {"x": 10 ** 400}, "angular": {"z": 0}})),
              (4, {"type": "INPUT", "id": "arm", "value": pa.array([1.5, 2.5])}),
              (5, inp("arm", {"arm": True})), (6, {"type": "INPUT", "id": "estop", "value": pa.array([], pa.uint8())}),
              (12, {"type": "STOP"})]
    rc, got, _ = run_main(tmp_path, monkeypatch, script)
    ids = [(cid, d) for _, cid, d in got]
    assert rc == 0 and ids[0] == cn.COMMAND_MODE and ids[-1] == cn.STANDBY         # the empty estop stopped it
    assert all(f in (cn.COMMAND_MODE, cn.ZERO, cn.STANDBY) for f in ids)

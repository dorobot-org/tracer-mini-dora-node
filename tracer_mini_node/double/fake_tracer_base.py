#!/usr/bin/env python3
"""Conformance double of the Tracer Mini base (AgileX CAN V2 subset), the double of driver agilex_tracer_v2
(robots/_drivers/agilex_tracer_v2.yaml). As Dora Nav's in-tree modules/chassis/tracer_dora_node/double/
fake_tracer_base.py, except that a 0x421 during remote control leaves control_mode 3, as on the car (candump
2026-11-22, tests/data/t2_rc: 421#00 at +0.54 s, control_mode stays 3 until the remote hands back). vcan* only.

events (stdout)  {"kind":"ready"}; {"kind":"motion","v","w"} for every 0x111; {"kind":"mode","mode":"command"|"standby"}
                 for every 0x421; {"kind":"ack","cmd"}; each with "t": time.monotonic()
commands (stdin) {"cmd":"event","name":"base_silent"|"rc_override"|"base_fault","on":bool},
                 {"cmd":"not_ready","name":"no_feedback"|"low_battery","on":bool}, {"cmd":"quit"}
the base         0x221 at 50 Hz and 0x211 at 5 Hz (as the real Tracer Mini); rc_override: control_mode 3 until it ends,
                 then standby; base_fault: vehicle_state 1 and error_code 1; low_battery 20.0 V instead of 26.0 V
                 Also --secs N: quit after N s (standalone dry runs)."""
import argparse
import json
import select
import signal
import socket
import sys
import threading
import time

from ..client import agilex_v2 as ag

MOTION_PERIOD_S = 0.02
STATE_PERIOD_S = 0.2
BATTERY_V, LOW_BATTERY_V = 26.0, 20.0


def _advance(deadline, t, period):
    """Next deadline: previous deadline + period (no drift); re-sync to t if over a period late."""
    if deadline is None or t - deadline >= period:
        return t + period
    return deadline + period


class FakeTracerBase:
    def __init__(self):
        self.control_mode = ag.CONTROL_STANDBY
        self.vehicle_state = 0
        self.error_code = 0
        self.battery_v = BATTERY_V
        self.feedback_on = True
        self.remote = False
        self.last_v = 0.0
        self.last_w = 0.0
        self.quit = False
        self._count = 0
        self._next_motion = None
        self._next_state = None

    def on_frame(self, can_id, data, t):
        b = bytes(data)
        if can_id == ag.MOTION_CMD_ID and len(b) == 8:
            self.last_v, self.last_w = ag.decode_motion_cmd(b)
            return [{"kind": "motion", "v": self.last_v, "w": self.last_w}]
        if can_id == ag.CTRL_MODE_ID and len(b) >= 1:
            if b[0] == ag.CONTROL_STANDBY:
                if not self.remote:
                    self.control_mode = ag.CONTROL_STANDBY
                return [{"kind": "mode", "mode": "standby"}]
            if b[0] == ag.CONTROL_CAN:
                if not self.remote:
                    self.control_mode = ag.CONTROL_CAN
                return [{"kind": "mode", "mode": "command"}]
        return []

    def on_command(self, cmd, t):
        if not isinstance(cmd, dict):
            return []
        name, on = cmd.get("name"), bool(cmd.get("on"))
        kind = cmd.get("cmd")
        if kind == "quit":
            self.quit = True
        elif name == "rc_override":
            self.remote = on
            self.control_mode = ag.CONTROL_RC if on else ag.CONTROL_STANDBY
        elif name == "base_fault":
            self.vehicle_state = self.error_code = 1 if on else 0
        elif name in ("base_silent", "no_feedback"):
            self.feedback_on = not on
        elif name == "low_battery":
            self.battery_v = LOW_BATTERY_V if on else BATTERY_V
        return [{"kind": "ack", "cmd": kind}]

    def periodic(self, t):
        if not self.feedback_on:
            return []
        out = []
        if self._next_motion is None or t >= self._next_motion:
            self._next_motion = _advance(self._next_motion, t, MOTION_PERIOD_S)
            out.append((ag.MOTION_STATE_ID, ag.encode_motion_state(self.last_v, self.last_w)))
        if self._next_state is None or t >= self._next_state:
            self._next_state = _advance(self._next_state, t, STATE_PERIOD_S)
            self._count = (self._count + 1) & 0xFF
            out.append((ag.SYSTEM_STATE_ID, ag.encode_system_state(self.vehicle_state, self.control_mode,
                                                                   self.battery_v, self.error_code, self._count)))
        return out


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="vcan0", help="a virtual CAN interface (vcan*): never a real link")
    ap.add_argument("--secs", type=float, help="quit after this many seconds (dry runs)")
    args = ap.parse_args(argv)
    if not args.iface.startswith("vcan"):    # a stand-in for the base must never talk on a real CAN bus
        print("fake_tracer_base: refusing --iface %r: the double runs on a vcan interface only" % args.iface,
              file=sys.stderr)
        return 2

    try:
        sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.bind((args.iface,))
    except (OSError, AttributeError) as e:
        print("fake_tracer_base: cannot open CAN interface %s: %s" % (args.iface, e), file=sys.stderr)
        return 2

    base = FakeTracerBase()
    lock = threading.Lock()
    out_lock = threading.Lock()
    stop = threading.Event()

    def emit(ev):
        ev = dict(ev, t=time.monotonic())
        with out_lock:
            sys.stdout.write(json.dumps(ev) + "\n")
            sys.stdout.flush()

    def send(frames):
        for cid, data in frames:
            try:
                sock.send(ag.pack_frame(cid, data))
            except OSError:
                pass

    def read_stdin():
        try:
            for line in sys.stdin:
                line = line.strip()
                if not line:
                    continue
                try:
                    cmd = json.loads(line)
                except ValueError:
                    continue
                if not isinstance(cmd, dict):
                    continue
                with lock:
                    evs = base.on_command(cmd, time.monotonic())
                    quit_ = base.quit
                for ev in evs:
                    emit(ev)
                if quit_:
                    break
        finally:
            stop.set()

    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    emit({"kind": "ready"})
    threading.Thread(target=read_stdin, daemon=True).start()
    try:
        t_quit = time.monotonic() + args.secs if args.secs else None
        while not stop.is_set() and (t_quit is None or time.monotonic() < t_quit):
            r, _, _ = select.select([sock], [], [], 0.002)
            if r:
                try:
                    cid, data = ag.unpack_frame(sock.recv(16))
                except OSError:
                    continue
                with lock:
                    evs = base.on_frame(cid, data, time.monotonic())
                for ev in evs:
                    emit(ev)
            with lock:
                frames = base.periodic(time.monotonic())
            send(frames)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

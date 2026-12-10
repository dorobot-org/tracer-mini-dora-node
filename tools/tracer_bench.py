#!/usr/bin/env python3
"""Bench for the Tracer Mini through TracerCore (tracer_mini_node.chassis_node), no dora.

  listen  read only, prints the base state every 0.5 s for --secs (sends nothing). The first step on a car.
  run     the step sequence below at 50 Hz; Ctrl-C at any time = the node's stop sequence (zeros, then standby)

Every received and sent frame goes to --log (jsonl). Per step it prints the commanded (v, w) and the base's 0x221
feedback (v, w) and the 0x251 / 0x252 motor rpm. A failing log (a full disk) is reported and otherwise ignored: it
never holds back a frame, and the stop sequence does not go through it.

`run` drives the real base: only with the wheels off the ground (or a clear area), the remote in hand, and the
operator's go. The caps here (--max-v 0.10, --max-w 0.30) are below the profile's (0.2 m/s, 0.6 rad/s).
  python3 tools/tracer_bench.py listen --port can_usb --secs 10
"""
import argparse
import json
import os
import signal
import struct
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from tracer_mini_node import chassis_node as cn  # noqa: E402
from tracer_mini_node.client import agilex_v2 as ag  # noqa: E402

MOTOR_IDS = (0x251, 0x252)
ALL_IDS = (ag.SYSTEM_STATE_ID, ag.MOTION_STATE_ID, ag.RC_STATE_ID, ag.ODOMETRY_ID) + MOTOR_IDS


def steps(v, w):
    # (name, seconds, v, w or None (= no cmd_vel: the command goes stale))
    return [
        ("hold_zero", 2.0, 0.0, 0.0),
        ("forward", 3.0, v, 0.0),
        ("zero", 2.0, 0.0, 0.0),
        ("turn_left", 3.0, 0.0, w),
        ("turn_right", 3.0, 0.0, -w),
        ("arc_left", 3.0, v, w),
        ("zero", 2.0, 0.0, 0.0),
        ("fwd_then_stale", 2.0, v, 0.0),
        ("stale_cmd", 2.0, None, None),
    ]


class Bench:
    def __init__(self, a):
        self.cfg = cn.check_config({"port": a.port, "max_v": a.max_v, "max_w": a.max_w,
                                    "min_battery_v": a.min_battery_v})
        self.core = cn.TracerCore(self.cfg)
        self.sock = cn.open_can(a.port, ALL_IDS)
        self.send_raw = cn.Sender(self.sock, "tracer_bench")
        self.log = open(a.log, "a", buffering=1)
        self.log_failed = 0
        self.t0 = time.monotonic()
        self.rpm = {}
        self.odo = None
        self.rc = None

    def w(self, **kv):
        """One jsonl line; never raises (a full disk, a closed file): counted, reported at the 1st / 100th / 10000th."""
        try:
            kv["t"] = round(time.monotonic() - self.t0, 4)
            self.log.write(json.dumps(kv) + "\n")
        except Exception as e:
            self.log_failed += 1
            if self.log_failed in (1, 100, 10000):
                try:
                    print("tracer_bench: log write failed (%d so far): %s" % (self.log_failed, e), file=sys.stderr)
                except Exception:
                    pass

    def send(self, frames):
        self.send_raw(frames)                   # first: nothing after it may hold back a stop frame
        for cid, data in frames:
            self.w(dir="tx", id=hex(cid), data=bytes(data).hex())

    def poll(self):
        t = time.monotonic()
        fr = cn.drain(self.sock)
        for cid, data in fr:
            self.w(dir="rx", id=hex(cid), data=bytes(data).hex())
            try:
                if cid in MOTOR_IDS:
                    self.rpm[cid] = struct.unpack(">hhi", bytes(data)[:8])[0]
                elif cid == ag.ODOMETRY_ID:
                    self.odo = ag.decode_odometry(data)
                elif cid == ag.RC_STATE_ID:
                    self.rc = bytes(data).hex()
            except struct.error:
                pass
        return fr, t

    def feed(self):
        fr, t = self.poll()
        for cid, data in fr:
            self.core.on_frame(cid, data, t)
        return t

    def status(self):
        b = self.core.base
        return ("mode %-9s reason %-24s ctrl %2d veh %2d err 0x%04x bat %.1f V | fb v %+.3f w %+.3f | rpm %s | odo %s"
                % (self.core.mode, self.core.reason, b["control_mode"], b["vehicle_state"], b["error_code"],
                   b["battery_v"], b["v"], b["w"], [self.rpm.get(i) for i in MOTOR_IDS], self.odo))


def listen(b, secs):
    end = time.monotonic() + secs
    nxt = 0.0
    while time.monotonic() < end:
        t = b.feed()
        if t >= nxt:
            print(b.status(), flush=True)
            nxt = t + 0.5
        time.sleep(cn.TICK_S)


def run(b, a):
    halt = {"flag": False}
    signal.signal(signal.SIGINT, lambda *_: halt.update(flag=True))
    signal.signal(signal.SIGTERM, lambda *_: halt.update(flag=True))
    listen(b, 1.0)
    if halt["flag"]:
        print("Ctrl-C before arming: nothing sent")
        return 1
    try:
        rc = _drive(b, a, halt)
    finally:      # however _drive ends (an exception too): disarm -> zeros for stop_hold_s -> standby
        stop(b)
    listen(b, 2.0)
    return rc


def stop(b):
    """Disarm -> zeros for stop_hold_s -> standby (cn.run_stop_sequence: a failing poll or send still ends in its
    last-resort zeros and standby). Logging and printing come after the frames and cannot stop them."""
    if b.core.mode == "armed":
        b.core.on_arm(time.monotonic(), {"arm": False})    # -> stopping; sends nothing itself
    sent = cn.run_stop_sequence(b.core, time.monotonic, time.sleep, lambda: b.poll()[0], b.send)
    b.w(ev="stopped", frames=len(sent), reason=b.core.reason, log_failed=b.log_failed)
    try:
        print("stopped: %d stop frames, reason %s%s" % (len(sent), b.core.reason,
                                                         ", %d log writes failed" % b.log_failed if b.log_failed else ""))
    except Exception:
        pass


def _drive(b, a, halt):
    t = b.feed()
    b.send(b.core.on_arm(t, {"arm": True}))
    b.w(ev="arm", mode=b.core.mode, reason=b.core.reason)
    if b.core.mode != "armed":
        print("arm refused: %s" % b.core.reason)
        return 1
    print("armed")
    aborted = None
    for name, secs, v, w in steps(a.v, a.w):
        if halt["flag"] or b.core.mode != "armed":
            break
        print("--- %s %.1fs cmd v %s w %s" % (name, secs, v, w), flush=True)
        b.w(ev="step", name=name, v=v, w=w)
        t_end = time.monotonic() + secs
        acc = []
        nxt = 0.0
        while time.monotonic() < t_end and not halt["flag"]:
            t = b.feed()
            if v is not None:
                b.core.on_cmd_vel(t, {"linear": {"x": v}, "angular": {"z": w}})
            frames, _ = b.core.tick(t)
            b.send(frames)
            if b.core.mode != "armed":
                aborted = b.core.reason
                break
            acc.append((b.core.last_cmd, b.core.base["v"], b.core.base["w"]))
            if t >= nxt:
                print("  sent v %+.3f w %+.3f | %s" % (b.core.last_cmd + (b.status(),)), flush=True)
                nxt = t + 0.5
            time.sleep(cn.TICK_S)
        if acc:
            tail = acc[len(acc) // 2:]
            print("  [%s] second half: fb v %+.3f w %+.3f" % (
                name, sum(x[1] for x in tail) / len(tail), sum(x[2] for x in tail) / len(tail)), flush=True)
        if aborted:
            print("node disarmed itself: %s" % aborted)
            break
    if halt["flag"]:
        print("Ctrl-C: stopping")
    return 0 if not aborted else 3


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("what", choices=("listen", "run"))
    p.add_argument("--port", default="can_usb")
    p.add_argument("--secs", type=float, default=5.0)
    p.add_argument("--v", type=float, default=0.05, help="m/s (default 0.05)")
    p.add_argument("--w", type=float, default=0.2, help="rad/s (default 0.2)")
    p.add_argument("--max-v", type=float, default=0.10)
    p.add_argument("--max-w", type=float, default=0.30)
    p.add_argument("--min-battery-v", type=float, default=22.0)
    p.add_argument("--log", default="tracer_bench_%s.jsonl" % time.strftime("%Y%m%d_%H%M%S"),
                   help="jsonl log (default: in the current directory)")
    a = p.parse_args()
    if not 0 <= a.v <= a.max_v or abs(a.w) > a.max_w:
        p.error("--v / --w outside the caps (0 <= v <= --max-v, |w| <= --max-w)")
    b = Bench(a)
    print("log %s" % a.log)
    if a.what == "listen":
        listen(b, a.secs)
        return 0
    return run(b, a)


if __name__ == "__main__":
    sys.exit(main())

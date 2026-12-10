#!/usr/bin/env python3
"""tracer_mini_node.chassis_node -- the Dora Nav chassis adapter for the AgileX Tracer Mini (CAN protocol V2), after
Dora Nav's docs/CHASSIS_CONTRACT.md v1 (differential drive).

Driver agilex_tracer_v2 (robots/_drivers/agilex_tracer_v2.yaml of this package), robot robots/agilex_tracer_mini. dora
starts it through nodes/chassis.py (or the tracer-mini-chassis entry point); run with the venv python.

A Python port of Dora Nav's in-tree C++ node modules/chassis/tracer_dora_node (TracerCore, verified on the car
2026-11-21/22/25), with raw SocketCAN instead of ugv_sdk; the structure follows agilex-hunter-dora-node.

TracerCore: pure logic, explicit times, (can_id, data) frames in and out; no I/O.
  disarmed  sends nothing (boot). Odometry from the base's 0x221 is still integrated, only while it is fresh; its w
            times odom_yaw_scale (config, default 1.0: skid-steer wheels over-report turning; odometry only)
  arm       refused when stopping / estop / no 0x211 within base_silent_s / control_mode 2 or 3 (remote) /
            vehicle_state != 0 or error_code != 0 / battery < min_battery_v; else one 0x421#01 -> armed
  armed     every tick one 0x111: the latest cmd_vel if it is <= cmd_timeout_s old and the base feedback is
            <= link_fresh_s old, capped to v in [0, max_v] (no reverse) and |w| <= max_w; else zeros. Zeros on stale
            feedback matter for a pulled CAN cable: the USB-CAN adapter queues frames and replays them on reconnect,
            so the queue must end in zeros. Disarms on base_silent (no base frame for base_silent_s),
            base_state_silent (0x221 still fresh but no 0x211 for base_silent_s: remote control and faults would go
            unseen), rc_override, base_fault, base_not_in_can_mode (control_mode != 1 can_mode_grace_s after arming),
            upstream_lost
  stopping  zeros for stop_hold_s, then 0x421#00, then silence. Re-arming is always explicit
  after a base_silent stop the standby probably never reached the base: when the base reports again and is still in
            CAN mode (1), one more 0x421#00 (the only frame ever sent while disarmed)
  state     {"mode","armed","estop","reason","control_mode","vehicle_state","error_code","battery_v","rc"?} every 0.2 s
            and on change; rc (chassis contract 1.1, optional) = control_mode 2 or 3 (RC_MODES, the same test as the
            arm refusal and rc_override), left out before the base's first 0x211. Dora Nav's in-tree C++ node counts
            only 3; the Tracer Mini reports its remote as 3 (tests/data/t2_rc)
"""
import json
import math
import signal
import struct
import sys
import time
import traceback

from .client import agilex_v2 as ag
from .client.can_bus import Link, Sender, drain, drain_stamped, open_can  # noqa: F401  (re-exported)

TICK_S = 0.02
STATE_PERIOD_S = 0.2
STOP_SLACK_S = 0.3
_EPS = 1e-9

ZERO = (ag.MOTION_CMD_ID, ag.encode_motion_cmd(0.0, 0.0))
STANDBY = (ag.CTRL_MODE_ID, ag.encode_ctrl_mode(ag.CONTROL_STANDBY))
COMMAND_MODE = (ag.CTRL_MODE_ID, ag.encode_ctrl_mode(ag.CONTROL_CAN))
TIMES = ("cmd_timeout_s", "stop_hold_s", "base_silent_s", "link_fresh_s", "can_mode_grace_s")


def _num(x):
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        return False
    try:
        return math.isfinite(x)
    except OverflowError:                       # an int too large for a float
        return False


def check_config(cfg, where="config"):
    if not isinstance(cfg, dict):
        raise ValueError("%s: expected a JSON object" % where)
    if not isinstance(cfg.get("port"), str) or not cfg["port"]:
        raise ValueError("%s: port must be a CAN interface name" % where)
    for k in ("max_v", "max_w"):
        if not _num(cfg.get(k)) or cfg[k] < 0:
            raise ValueError("%s: %s must be a number >= 0" % (where, k))
    for k in TIMES + ("min_battery_v",):
        if k in cfg and (not _num(cfg[k]) or cfg[k] < 0):
            raise ValueError("%s: %s must be a number >= 0" % (where, k))
    if float(cfg.get("cmd_timeout_s", 0.5)) > 0.5:
        raise ValueError("%s: cmd_timeout_s must be <= 0.5 (contract)" % where)
    if "odom_yaw_scale" in cfg and (not _num(cfg["odom_yaw_scale"]) or not 0.5 <= cfg["odom_yaw_scale"] <= 1.5):
        raise ValueError("%s: odom_yaw_scale must be a number in [0.5, 1.5] (a factor, not a percentage)" % where)
    return cfg


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


class TracerCore:
    def __init__(self, cfg):
        self.cmd_timeout_s = float(cfg.get("cmd_timeout_s", 0.5))
        self.stop_hold_s = float(cfg.get("stop_hold_s", 0.5))
        self.max_v, self.max_w = float(cfg["max_v"]), float(cfg["max_w"])
        self.min_battery_v = float(cfg.get("min_battery_v", 22.0))
        self.base_silent_s = float(cfg.get("base_silent_s", 1.0))
        self.link_fresh_s = float(cfg.get("link_fresh_s", 0.15))
        self.can_mode_grace_s = float(cfg.get("can_mode_grace_s", 1.0))
        self.odom_yaw_scale = float(cfg.get("odom_yaw_scale", 1.0))   # odometry only; commands go out as given
        self.mode, self.reason = "disarmed", "boot"
        self.estop = False
        self.standby_pending = False
        self.armed_since = self.stop_since = None
        self.cmd_t, self.cmd_v, self.cmd_w = None, 0.0, 0.0
        self.base_t = None          # last 0x211 or 0x221
        self.sys_t = None           # last 0x211
        self.motion_t = None        # last 0x221: what the odometry integrates (v, w)
        self.base = {"vehicle_state": -1, "control_mode": -1, "error_code": 0, "battery_v": 0.0, "v": 0.0, "w": 0.0}
        self.last_cmd = (0.0, 0.0)  # (v, w) of the last 0x111
        self.x = self.y = self.yaw = 0.0
        self._odom_t = None
        self._last_key = self._last_state_t = None

    # --- inputs ---

    def on_frame(self, can_id, data, t):
        """A frame from the base, received at t (never moves the last-heard times backwards)."""
        if self.base_t is not None:
            t = max(t, self.base_t)
        try:
            if can_id == ag.SYSTEM_STATE_ID:
                s = ag.decode_system_state(data)
                for k in ("vehicle_state", "control_mode", "error_code", "battery_v"):
                    self.base[k] = s[k]
                self.base_t = self.sys_t = t
            elif can_id == ag.MOTION_STATE_ID:
                self.base.update(ag.decode_motion_state(data))
                self.base_t = self.motion_t = t
        except (struct.error, ValueError, IndexError):
            pass

    def on_cmd_vel(self, t, msg):
        lin, ang = msg.get("linear"), msg.get("angular")
        if not isinstance(lin, dict) or not isinstance(ang, dict):
            return []
        v, w = lin.get("x"), ang.get("z")
        if _num(v) and _num(w):
            self.cmd_t, self.cmd_v, self.cmd_w = t, float(v), float(w)
        return []

    def on_arm(self, t, msg):
        arm = msg.get("arm") if isinstance(msg, dict) else None
        if not isinstance(arm, bool):
            return []
        if not arm:
            self._begin_stop(t, "disarm")
            return []
        if self.mode == "armed":
            return []                   # never a second 0x421
        if self.mode == "stopping":
            return self._refuse("stopping")
        if self.estop:
            return self._refuse("estop")
        b = self.base
        if self.sys_t is None or t - self.sys_t > self.base_silent_s:     # 0x211 itself, not 0x221 (review)
            return self._refuse("no_base_state")
        if b["control_mode"] in ag.RC_MODES:
            return self._refuse("rc_mode")
        if b["vehicle_state"] != 0 or b["error_code"] != 0:
            return self._refuse("base_fault")
        if b["battery_v"] < self.min_battery_v:
            return self._refuse("low_battery")
        self.mode, self.reason, self.armed_since, self.standby_pending = "armed", "armed", t, False
        return [COMMAND_MODE]

    def on_estop(self, t, msg):
        """{"estop": bool}; anything else (None, not an object, no key, not a bool) is an e-stop (contract item 14)."""
        on = msg.get("estop") if isinstance(msg, dict) else None
        if not isinstance(on, bool):
            on = True
        self.estop = on
        if on:
            self._begin_stop(t, "estop")
        return []

    def on_upstream_lost(self, t):
        self._begin_stop(t, "upstream_lost")

    def on_stop(self, t):
        """Stop event or signal: stop if armed. True when there is a stop sequence to tick through."""
        self._begin_stop(t, "shutdown")
        return self.mode == "stopping"

    # --- the 50 Hz tick ---

    def tick(self, t):
        """-> (frames to send, the state message or None when not due)."""
        frames = []
        b = self.base
        live = self.base_t is not None and t - self.base_t <= self.link_fresh_s + _EPS
        if self._odom_t is not None and t > self._odom_t and live:     # Euler, as ROS tracer_base
            dt = t - self._odom_t
            w = b["w"] * self.odom_yaw_scale
            self.x += b["v"] * math.cos(self.yaw) * dt
            self.y += b["v"] * math.sin(self.yaw) * dt
            self.yaw = math.atan2(math.sin(self.yaw + w * dt), math.cos(self.yaw + w * dt))
        if self._odom_t is None or t > self._odom_t:
            self._odom_t = t
        if self.mode == "armed":
            heard = self.base_t if self.base_t is not None else self.armed_since
            if t - heard > self.base_silent_s:
                self._begin_stop(t, "base_silent")
                self.standby_pending = True
            elif live and (self.sys_t is None or t - self.sys_t > self.base_silent_s):
                self._begin_stop(t, "base_state_silent")     # 0x221 goes on but no 0x211: blind to remote / faults
            elif b["control_mode"] in ag.RC_MODES:
                self._begin_stop(t, "rc_override")
            elif b["vehicle_state"] != 0 or b["error_code"] != 0:
                self._begin_stop(t, "base_fault")
            elif live and b["control_mode"] != ag.CONTROL_CAN and t - self.armed_since > self.can_mode_grace_s + _EPS:
                self._begin_stop(t, "base_not_in_can_mode")
        if self.mode == "armed":
            fresh = live and self.cmd_t is not None and t - self.cmd_t <= self.cmd_timeout_s + _EPS
            if fresh:
                v, w = _clamp(self.cmd_v, 0.0, self.max_v), _clamp(self.cmd_w, -self.max_w, self.max_w)
            else:
                v, w = 0.0, 0.0
            self.last_cmd = (v, w)
            frames.append((ag.MOTION_CMD_ID, ag.encode_motion_cmd(v, w)))
        elif self.mode == "stopping":
            if t - self.stop_since < self.stop_hold_s - _EPS:
                self.last_cmd = (0.0, 0.0)
                frames.append(ZERO)
            else:
                frames.append(STANDBY)
                if live:
                    self.standby_pending = False     # the base is listening: this standby got there
                self.mode = "disarmed"
        elif self.standby_pending and live:          # disarmed after base_silent, and the base is back
            self.standby_pending = False
            if b["control_mode"] == ag.CONTROL_CAN:
                frames.append(STANDBY)
        return frames, self._state(t)

    def final_frames(self, t):
        """Last resort, no ticks left: three zeros and a standby at once unless disarmed."""
        if self.mode == "disarmed":
            return []
        self.mode, self.reason, self.stop_since = "disarmed", "shutdown", t
        return [ZERO, ZERO, ZERO, STANDBY]

    def odom(self, t, seq, stamp_mono=None):
        """Odometry JSON, odom.wheel/v2 (frame wheel_odom -> wheel_base_footprint, not Super-LIO's odom -> base_footprint).
        stamp_mono: host CLOCK_MONOTONIC seconds of the 0x221 this integrates; header.timestamp stays the node clock."""
        b = self.base
        hdr = {"timestamp": t, "seq": seq, "frame_id": "wheel_odom", "child_frame_id": "wheel_base_footprint"}
        if stamp_mono is not None:
            hdr["stamp_mono"] = stamp_mono
        return {"header": hdr,
                "pose": {"position": {"x": self.x, "y": self.y, "z": 0.0},
                         "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(self.yaw / 2), "w": math.cos(self.yaw / 2)}},
                "twist": {"linear": {"x": b["v"], "y": 0.0, "z": 0.0},
                          "angular": {"x": 0.0, "y": 0.0, "z": b["w"] * self.odom_yaw_scale}}}

    def _refuse(self, why):
        self.reason = "arm_refused:" + why
        return []

    def _begin_stop(self, t, why):
        if self.mode != "armed":
            return
        self.mode, self.reason, self.stop_since = "stopping", why, t

    def _state(self, t):
        b = self.base
        key = (self.mode, self.reason, b["control_mode"], b["vehicle_state"], b["error_code"], self.estop)
        due = self._last_state_t is None or key != self._last_key or t - self._last_state_t >= STATE_PERIOD_S - _EPS
        if not due:
            return None
        self._last_key, self._last_state_t = key, t
        out = {"mode": self.mode, "armed": self.mode == "armed", "estop": self.estop, "reason": self.reason,
               "control_mode": b["control_mode"], "vehicle_state": b["vehicle_state"],
               "error_code": b["error_code"], "battery_v": b["battery_v"]}
        if b["control_mode"] >= 0:      # rc (chassis contract 1.1, optional): unknown before the base's first 0x211
            out["rc"] = b["control_mode"] in ag.RC_MODES
        return out


def run_stop_sequence(core, now, sleep, poll, send):
    """Stop / signal / stream end: if armed, the normal way out (zeros for stop_hold_s, then standby), ticked here;
    then final_frames (nothing when disarmed). Returns every frame sent.

    Nothing may keep the stop frames from going out: a failing poll counts as no frames (the ticks go on), and if the
    ticking itself breaks (a send, the clock) final_frames -- zeros and a standby at once -- still go out before the
    error propagates."""
    sent = []
    try:
        t = now()
        if core.on_stop(t):
            t_end = t + core.stop_hold_s + STOP_SLACK_S
            while core.mode == "stopping" and now() < t_end:
                t = now()
                try:
                    received = poll()
                except Exception:
                    received = []
                for cid, data in received:
                    core.on_frame(cid, data, t)
                frames, _ = core.tick(t)
                send(frames)
                sent += frames
                if core.mode != "stopping":
                    break
                sleep(TICK_S)
    finally:
        try:
            t = now()
        except Exception:
            t = 0.0
        last = core.final_frames(t)
        send(last)
        sent += last
    return sent


def value_json(value):
    """A dora input's bytes as JSON, or None (empty, not uint8, not JSON)."""
    try:
        arr = value.to_numpy(zero_copy_only=False)
        if str(arr.dtype) != "uint8":
            return None
        b = bytes(arr)
        return json.loads(b.decode("utf-8")) if b else None
    except Exception:
        return None


def main(argv=None):
    """The dora node. Every event is handled on its own (an error is logged, counted and the loop goes on: the core
    keeps ticking). However the loop ends -- Stop, a signal, the stream ending, an error outside an event -- the stop
    sequence runs while the CAN socket is still open: if armed, zeros for stop_hold_s, then standby. Exit 1 after an
    error outside an event (dora's restart_policy on-failure restarts it, disarmed), else 0."""
    argv = sys.argv if argv is None else argv
    if len(argv) < 2:
        print("usage: tracer-mini-chassis <config.json>", file=sys.stderr)
        return 2
    try:
        with open(argv[1]) as f:
            cfg = json.load(f)
        if 'execution' in cfg:
            from .execution.runtime import run_node
            return run_node(cfg['execution'])
        cfg = check_config(cfg, argv[1])
        link = Link(cfg["port"])
    except (OSError, ValueError) as e:
        print("tracer_mini: %s" % e, file=sys.stderr)
        return 2

    t0 = time.monotonic()

    def now():
        return time.monotonic() - t0

    core = TracerCore(cfg)
    send = Sender(link)
    flag = {"signal": False}
    errors = {"n": 0}

    def oops(where):
        errors["n"] += 1
        if errors["n"] in (1, 2, 3, 100, 10000):
            print("tracer_mini: error handling %s (%d so far):" % (where, errors["n"]), file=sys.stderr)
            traceback.print_exc()

    def on_signal(*_):
        flag["signal"] = True
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    print("tracer_mini: %s: port %s, caps %.3g m/s / %.3g rad/s, cmd timeout %.3g s; DISARMED (listening only)"
          % (argv[1], cfg["port"], core.max_v, core.max_w, core.cmd_timeout_s), flush=True)
    why, rc = "stream_end", 0
    state = {"seq": 0, "said": None, "bad_estop": 0}
    try:
        import numpy as np
        import pyarrow as pa
        from dora import Node

        def out(node, oid, msg):
            try:
                node.send_output(oid, pa.array(np.frombuffer(json.dumps(msg).encode(), np.uint8)))
            except Exception:
                oops("send_output " + oid)

        def on_tick(node, t):
            if core.mode == "disarmed":       # never while armed or stopping: a reopen must not cut a stop short
                link.maybe_reopen(t, None if core.base_t is None else t - core.base_t)
            for cid, data, age in link.drain():
                core.on_frame(cid, data, t - age)
            frames, st = core.tick(t)
            send(frames)
            state["seq"] += 1
            # t is time.monotonic() - t0; the 0x221's receive time, back on the host CLOCK_MONOTONIC (before the
            # first 0x221 there is nothing to integrate: the tick's own time)
            out(node, "odom", core.odom(t, state["seq"], t0 + (t if core.motion_t is None else core.motion_t)))
            if st is not None:
                st["timestamp"] = time.time()
                out(node, "state", st)
                said = (st["mode"], st["reason"], st["control_mode"], st["error_code"])
                if said != state["said"]:
                    print("tracer_mini: %s (%s), control_mode %s, error 0x%x, battery %.1f V"
                          % (st["mode"], st["reason"], st["control_mode"], st["error_code"], st["battery_v"]),
                          flush=True)
                    state["said"] = said

        node = Node()
        for ev in node:
            if flag["signal"]:
                why = "signal"
                break
            t = now()
            try:
                typ = ev["type"]
                if typ == "STOP":
                    why = "stop"
                    break
                if typ in ("INPUT_CLOSED", "NODE_FAILED"):
                    print("tracer_mini: an input closed or an upstream node failed: stopping if armed",
                          file=sys.stderr)
                    core.on_upstream_lost(t)
                    continue
                if typ != "INPUT":
                    continue
                iid = ev["id"]
                if iid == "tick":
                    on_tick(node, t)
                elif iid == "estop":
                    try:
                        msg = value_json(ev["value"])
                    except Exception:
                        msg = None
                    send(core.on_estop(t, msg))       # first: nothing after this may hold back an e-stop
                    if not (isinstance(msg, dict) and isinstance(msg.get("estop"), bool)):
                        if state["bad_estop"] % 100 == 0:
                            print("tracer_mini: malformed 'estop' message: taken as an e-stop", file=sys.stderr)
                        state["bad_estop"] += 1
                elif iid in ("cmd_vel", "arm"):
                    msg = value_json(ev["value"])
                    if isinstance(msg, dict):
                        send(getattr(core, "on_" + iid)(t, msg))
            except Exception:
                oops("event")
        if flag["signal"]:
            why = "signal"
    except Exception:
        traceback.print_exc()
        why, rc = "error", 1
    finally:
        try:
            sent = run_stop_sequence(core, now, time.sleep, lambda: [(c, d) for c, d, _ in link.drain()], send)
            print("tracer_mini: stopped (%s), %d stop frames, %d send failures, %d errors"
                  % (why, len(sent), send.failed, errors["n"]), flush=True)
        finally:
            link.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())

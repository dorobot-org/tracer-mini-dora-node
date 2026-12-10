"""TracerCore (chassis_node) -- the 25 TracerCore and 2 EstopMessage tests of Dora Nav's in-tree C++ node
(modules/chassis/tracer_dora_node/test/test_tracer_core.cpp at fd24411), ported one by one with the same numbers, plus
the Python node's own: config checks, remote control as mode 2, state cadence, the stop sequence, odometry format.

Harness plays the base and the CAN bus: healthy(t) puts one 0x211 and one 0x221 on the bus at t (standby, or CAN mode
once 0x421#01 went out, unless the frame got lost: mode_switch_works False), and it records every frame the core
sends as "mode" (0x421#01), "standby" (0x421#00) or "motion" (0x111, decoded)."""
import json
import math

import pytest

from tracer_mini_node import chassis_node as cn
from tracer_mini_node.client import agilex_v2 as ag

CFG = {"port": "vcan0", "max_v": 0.2, "max_w": 0.6}     # the C++ TracerParams defaults for everything else


def tk(k):
    return round(k * 0.02, 6)    # 50 Hz ticks


class Harness:
    def __init__(self, cfg=None, mode_switch_works=True):
        self.core = cn.TracerCore(dict(CFG, **(cfg or {})))
        self.mode_switch_works = mode_switch_works
        self.can_mode = False
        self.calls, self.motions = [], []
        self.v = self.w = 0.0

    def record(self, frames):
        for cid, data in frames:
            if (cid, data) == cn.COMMAND_MODE:
                self.calls.append("mode")
                if self.mode_switch_works:
                    self.can_mode = True
            elif (cid, data) == cn.STANDBY:
                self.calls.append("standby")
                self.can_mode = False
            elif cid == ag.MOTION_CMD_ID:
                self.calls.append("motion")
                self.motions.append(ag.decode_motion_cmd(data))
            else:
                raise AssertionError("unexpected frame %#x %s" % (cid, data.hex()))

    def count(self, what):
        return self.calls.count(what)

    def healthy(self, t, cm=None, vs=0, err=0, bat=25.0, v=None, w=None):
        """The base reports at t: 0x211 (control mode, state, battery) and 0x221 (v, w)."""
        if v is not None:
            self.v = v
        if w is not None:
            self.w = w
        cm = (1 if self.can_mode else 0) if cm is None else cm
        self.core.on_frame(ag.SYSTEM_STATE_ID, ag.encode_system_state(vs, cm, bat, err, 0), t)
        self.core.on_frame(ag.MOTION_STATE_ID, ag.encode_motion_state(self.v, self.w), t)

    def tick(self, t):
        frames, state = self.core.tick(t)
        self.record(frames)
        return state

    def arm(self, t, on=True):
        self.record(self.core.on_arm(t, {"arm": on}))

    def cmd(self, t, v, w):
        self.core.on_cmd_vel(t, {"linear": {"x": v}, "angular": {"z": w}})

    def run(self, k0, k1, cmd=True):
        for k in range(k0, k1):
            self.healthy(tk(k))
            if cmd:
                self.cmd(tk(k), 0.15, 0.1)
            self.tick(tk(k))


def armed(**kw):
    h = Harness(**kw)
    h.healthy(0.0)
    h.tick(0.0)
    h.arm(0.0)
    return h


# --- the C++ TracerCore tests ---

def test_unarmed_never_transmits():
    h = Harness()
    h.run(0, 200)
    assert h.calls == []
    h.tick(tk(200))
    assert h.core.mode == "disarmed"


def test_arm_enables_command_mode_once_then_streams():
    h = armed()
    h.run(1, 51)
    assert h.count("mode") == 1 and h.calls[0] == "mode"
    assert h.count("motion") == 50
    assert h.motions[-1] == (0.15, 0.1)


def test_arm_twice_sends_mode_once():
    h = armed()
    h.run(1, 10)
    h.arm(tk(10))
    h.run(10, 20)
    assert h.count("mode") == 1


@pytest.mark.parametrize("name,fields,reason", [
    ("fault", {"err": 0x8000}, "arm_refused:base_fault"),
    ("rc", {"cm": 3}, "arm_refused:rc_mode"),
    ("uart", {"cm": 2}, "arm_refused:rc_mode"),            # Python node: 2 is remote too (the Hunter's RC value)
    ("battery", {"bat": 21.5}, "arm_refused:low_battery"),
    ("no_state", None, "arm_refused:no_base_state"),
    ("vehicle_state", {"vs": 1}, "arm_refused:base_fault"),
])
def test_arm_refused_on_fault_rc_low_battery_or_no_state(name, fields, reason):
    h = Harness()
    if fields is not None:
        h.healthy(0.0, **fields)
    h.arm(0.0)
    h.tick(0.02)
    assert h.calls == [], name
    assert h.core.mode == "disarmed" and h.core.reason == reason, name


def test_stale_cmd_sends_zeros():
    h = armed()
    h.cmd(0.0, 0.15, 0.1)
    for k in range(1, 31):                      # no new command after t = 0
        h.healthy(tk(k))
        h.tick(tk(k))
    assert h.motions[20][0] == 0.15             # t = 0.42 s: still fresh
    assert h.motions[-1] == (0.0, 0.0)          # t = 0.60 s: older than 0.5 s
    h.tick(tk(31))
    assert h.core.mode == "armed"


def test_clamps_speed_no_reverse():
    h = armed()
    h.healthy(0.02)
    h.cmd(0.02, 0.5, -1.0)
    h.tick(0.02)
    assert h.motions[-1] == (0.2, -0.6)
    h.healthy(0.04)
    h.cmd(0.04, -0.1, 0.0)
    h.tick(0.04)
    assert h.motions[-1][0] == 0.0


def test_disarm_sends_zeros_then_standby_then_silence():
    h = armed()
    h.run(1, 10)
    before = len(h.calls)
    h.arm(tk(10), False)
    h.run(10, 60)
    after = h.calls[before:]
    zeros = 0
    while zeros < len(after) and after[zeros] == "motion":
        zeros += 1
    assert zeros == 25                          # 0.5 s of zeros at 50 Hz
    assert len(after) == 26 and after[-1] == "standby"   # ... then exactly one standby, then nothing
    assert all(m == (0.0, 0.0) for m in h.motions[-25:])
    h.tick(tk(60))
    assert h.core.mode == "disarmed"


def test_disarm_when_disarmed_is_silent():
    h = Harness()
    h.healthy(0.0)
    h.arm(0.0, False)
    h.run(0, 50)
    assert h.calls == []


def test_estop_disarms_and_arm_ignored_while_held():
    h = armed()
    h.run(1, 5)
    h.core.on_estop(tk(5), {"estop": True})
    h.run(5, 40)
    assert h.calls[-1] == "standby"
    n = len(h.calls)
    h.arm(tk(40))
    h.run(40, 50)
    assert len(h.calls) == n                    # arm ignored while the e-stop is held
    h.tick(tk(50))
    assert h.core.reason == "arm_refused:estop"
    h.core.on_estop(tk(51), {"estop": False})
    h.run(51, 60)
    assert len(h.calls) == n                    # releasing does not re-arm


def test_rc_takeover_disarms():
    h = armed()
    h.run(1, 5)
    for k in range(5, 40):
        h.healthy(tk(k), cm=3)
        h.cmd(tk(k), 0.15, 0.0)
        h.tick(tk(k))
    assert h.calls[-1] == "standby"
    h.tick(tk(40))
    assert h.core.reason == "rc_override"


def test_rc_release_stays_disarmed():
    h = armed()
    h.run(1, 5)
    for k in range(5, 40):
        h.healthy(tk(k), cm=3)
        h.tick(tk(k))
    n = len(h.calls)
    for k in range(40, 80):
        h.healthy(tk(k), cm=1)
        h.cmd(tk(k), 0.15, 0.0)
        h.tick(tk(k))
    assert len(h.calls) == n
    h.tick(tk(80))
    assert h.core.mode == "disarmed"


def test_base_silent_disarms():
    h = armed()
    h.run(1, 51)                                # status until t = 1.0
    for k in range(51, 104):                    # status stuck at 1.0, ticks to 2.06
        h.cmd(tk(k), 0.15, 0.0)
        h.tick(tk(k))
    h.tick(tk(104))
    assert h.core.reason == "base_silent"
    h.tick(tk(105))
    assert h.core.mode != "armed"


def test_shutdown_while_armed_sends_zeros_then_standby():
    h = armed()
    h.run(1, 10)
    before = len(h.motions)
    h.record(h.core.final_frames(tk(10)))
    assert len(h.motions) > before
    assert all(m[0] == 0.0 for m in h.motions[before:])
    assert h.calls[-1] == "standby"
    h2 = Harness()
    h2.record(h2.core.final_frames(0.0))
    assert h2.calls == []                       # nothing when not armed


def test_odom_integrates():
    h = Harness()
    for k in range(0, 51):
        h.healthy(tk(k), v=0.2, w=0.0)
        h.tick(tk(k))
    h.tick(tk(50))
    assert abs(h.core.x - 0.2) < 1e-6 and abs(h.core.yaw) < 1e-9
    for k in range(51, 101):
        h.healthy(tk(k), v=0.0, w=0.5)
        h.tick(tk(k))
    h.tick(tk(100))
    assert abs(h.core.yaw - 0.5) < 1e-6
    assert h.calls == []                        # reading odometry transmits nothing


def test_arm_refused_when_base_state_old():
    h = Harness()
    h.healthy(0.5)                              # the last report is 1.5 s old when arm arrives
    h.arm(2.0)
    assert h.calls == []
    h.tick(2.02)
    assert h.core.reason == "arm_refused:no_base_state"


@pytest.mark.parametrize("fields", [{"err": 0x0100}, {"vs": 2}])
def test_base_fault_while_armed_disarms(fields):
    h = armed()
    h.run(1, 5)
    for k in range(5, 40):
        h.healthy(tk(k), **fields)
        h.cmd(tk(k), 0.15, 0.0)
        h.tick(tk(k))
    assert h.calls[-1] == "standby"
    assert all(m[0] == 0.0 for m in h.motions[4:])
    h.tick(tk(40))
    assert h.core.reason == "base_fault"


def test_shutdown_during_stopping_still_sends_standby():
    h = armed()
    h.run(1, 10)
    h.arm(tk(10), False)
    h.run(10, 15)                               # stopping: zeros, standby not sent yet
    assert h.count("standby") == 0
    h.record(h.core.final_frames(tk(15)))
    assert h.calls[-1] == "standby"
    n = len(h.calls)
    h.run(16, 60)
    assert len(h.calls) == n                    # and nothing after


def test_armed_sends_zeros_while_base_feedback_stale():
    # a CAN cable pulled while driving: frames pile up in the adapter and go out on reconnect, so the queue must end
    # in zeros; still armed until base_silent_s
    h = armed()
    h.run(1, 10)                                # feedback until t = 0.18
    for k in range(10, 30):                     # feedback stuck at 0.18
        h.cmd(tk(k), 0.15, 0.1)
        h.tick(tk(k))
    assert h.motions[15][0] == 0.15             # tick 16, t = 0.32: 0.14 s old
    assert all(m == (0.0, 0.0) for m in h.motions[16:])   # ticks 17..29: older than 0.15 s
    h.tick(tk(30))
    assert h.core.mode == "armed"
    h.run(31, 35)                               # feedback back within base_silent_s: commands again
    assert h.motions[-1][0] == 0.15


def test_standby_once_when_base_returns_in_can_mode_after_silence():
    h = armed()
    h.run(1, 10)                                # feedback until t = 0.18
    for k in range(10, 150):                    # silent: base_silent at 1.18 s, zeros, standby, disarmed
        h.tick(tk(k))
    h.tick(tk(150))
    assert h.core.mode == "disarmed"
    n = len(h.calls)
    for k in range(151, 200):                   # back, still in CAN mode
        h.healthy(tk(k), cm=1)
        h.tick(tk(k))
    assert len(h.calls) == n + 1 and h.calls[-1] == "standby"


def test_no_standby_when_base_returns_in_standby():
    h = armed()
    h.run(1, 10)
    for k in range(10, 150):
        h.tick(tk(k))
    n = len(h.calls)
    for k in range(151, 200):
        h.healthy(tk(k), cm=0)
        h.tick(tk(k))
    assert len(h.calls) == n


def test_upstream_lost_while_armed_stops():
    h = armed()
    h.run(1, 10)
    m = len(h.motions)
    h.core.on_upstream_lost(tk(10))
    h.run(10, 60)
    assert h.calls[-1] == "standby"
    assert all(x[0] == 0.0 for x in h.motions[m:])
    h.tick(tk(60))
    assert h.core.reason == "upstream_lost"
    h2 = Harness()
    h2.healthy(0.0)
    h2.core.on_upstream_lost(0.0)
    h2.run(0, 50)
    assert h2.calls == []                       # nothing when not armed


def test_armed_but_base_not_in_can_mode_stops():
    h = armed(mode_switch_works=False)          # 0x421#01 lost
    h.run(1, 50)
    h.healthy(tk(50))
    h.tick(tk(50))
    assert h.core.mode == "armed"               # 1.0 s: still inside the grace period
    h.run(51, 100)
    assert h.calls[-1] == "standby"
    h.tick(tk(100))
    assert h.core.reason == "base_not_in_can_mode"
    h2 = armed()                                # a base that did switch stays armed
    h2.run(1, 100)
    h2.tick(tk(100))
    assert h2.core.mode == "armed"


def test_shutdown_request_holds_zeros_then_standby():
    h = armed()
    h.run(1, 10)
    before = len(h.calls)
    assert h.core.on_stop(tk(10))
    for k in range(10, 60):
        h.healthy(tk(k))
        h.tick(tk(k))
    after = h.calls[before:]
    assert len(after) == 26 and after[-1] == "standby"   # 25 zeros, then one standby
    assert all(m[0] == 0.0 for m in h.motions[-25:])
    h.tick(tk(60))
    assert h.core.reason == "shutdown"
    h2 = Harness()
    assert not h2.core.on_stop(0.0)
    h2.run(0, 30, cmd=False)
    assert h2.calls == []


def test_arm_while_stopping_refused_with_reason():
    h = armed()
    h.run(1, 10)
    h.arm(tk(10), False)
    h.run(10, 15)
    h.arm(tk(15))
    h.healthy(tk(15))
    h.tick(tk(15))
    assert h.core.reason == "arm_refused:stopping"
    assert h.count("mode") == 1


def test_odom_holds_while_base_silent():
    h = Harness()
    for k in range(0, 26):
        h.healthy(tk(k), v=0.2)
        h.tick(tk(k))                           # x = 0.1 at t = 0.5
    for k in range(26, 76):                     # feedback stuck at t = 0.5 with v = 0.2
        h.tick(tk(k))
    h.tick(tk(76))
    assert abs(h.core.x - 0.128) < 1e-6         # integrated only while <= 0.15 s old (ticks 26..32)


# --- estop input parsing (docs/CHASSIS_CONTRACT.md item 14): a malformed message is an e-stop ---

class _Value:
    """Stands in for a dora input value (pyarrow array of uint8)."""

    def __init__(self, raw, dtype="uint8"):
        self.raw, self.dtype = raw, dtype

    def to_numpy(self, zero_copy_only=False):
        import numpy as np
        return np.frombuffer(self.raw, np.uint8) if self.dtype == "uint8" else np.zeros(2, np.float32)


def _estop(raw, dtype="uint8"):
    h = armed()
    h.run(1, 3)
    h.core.on_estop(tk(3), cn.value_json(_Value(raw, dtype)))
    return h.core


def test_estop_well_formed_values_pass_through():
    assert _estop(b'{"estop":true}').estop is True
    c = _estop(b'{"estop": false, "extra": 1}')
    assert c.estop is False and c.mode == "armed"


@pytest.mark.parametrize("raw", [b"", b"{", b"not json", b"[]", b"true", b"{}", b'{"estop":"false"}', b'{"estop":0}',
                                 b'{"estop":null}', b'{"stop":false}', b"\xff\xfe"])
def test_estop_malformed_counts_as_estop(raw):
    c = _estop(raw)
    assert c.estop is True and c.mode == "stopping" and c.reason == "estop", raw


def test_estop_not_bytes_counts_as_estop():
    c = _estop(b"", dtype="float32")
    assert c.estop is True and c.mode == "stopping"


# --- the Python node's own ---

@pytest.mark.parametrize("cfg", [
    {}, {"port": ""}, {"port": "can0"}, {"port": "can0", "max_v": 0.2}, {"port": "can0", "max_v": -1, "max_w": 0.6},
    {"port": "can0", "max_v": 0.2, "max_w": float("nan")}, {"port": "can0", "max_v": 0.2, "max_w": True},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "cmd_timeout_s": 0.6},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "stop_hold_s": "0.5"},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "odom_yaw_scale": 0},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "odom_yaw_scale": -0.88},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "odom_yaw_scale": 0.49},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "odom_yaw_scale": 1.51},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "odom_yaw_scale": 88},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "odom_yaw_scale": "0.88"},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "odom_yaw_scale": True},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "odom_yaw_scale": float("nan")},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "odom_yaw_scale": float("inf")},
    {"port": "can0", "max_v": 0.2, "max_w": 0.6, "odom_yaw_scale": None},
])
def test_check_config_rejects(cfg):
    with pytest.raises(ValueError):
        cn.check_config(cfg)


def test_check_config_accepts_the_default_plus_profile():
    import os
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    with open(os.path.join(here, "tracer_mini_node", "config", "agilex_tracer_v2_default.json")) as f:
        cfg = json.load(f)
    cfg.update(port="can_usb", max_v=0.2, max_w=0.6)
    cn.check_config(cfg)
    c = cn.TracerCore(cfg)
    assert (c.cmd_timeout_s, c.stop_hold_s, c.min_battery_v, c.base_silent_s, c.link_fresh_s, c.can_mode_grace_s) \
        == (0.5, 0.5, 22.0, 1.0, 0.15, 1.0)
    assert c.odom_yaw_scale == 1.0              # the default: the base's w as reported


@pytest.mark.parametrize("scale", [0.5, 0.88, 1, 1.5])
def test_check_config_accepts_odom_yaw_scale(scale):
    cn.check_config(dict(CFG, odom_yaw_scale=scale))
    assert cn.TracerCore(dict(CFG, odom_yaw_scale=scale)).odom_yaw_scale == scale


def test_rc_mode_2_while_armed_is_rc_override():
    h = armed()
    h.run(1, 5)
    h.healthy(tk(5), cm=2)
    h.tick(tk(5))
    assert h.core.mode == "stopping" and h.core.reason == "rc_override"


def test_bad_cmd_vel_is_ignored():
    h = armed()
    h.run(1, 3)
    for bad in ({"linear": {"x": float("nan")}, "angular": {"z": 0.0}}, {"linear": 0.1, "angular": {"z": 0}},
                {"linear": {"x": True}, "angular": {"z": 0.0}}, {"angular": {"z": 0.1}}, {}):
        h.core.on_cmd_vel(tk(3), bad)
    h.healthy(tk(3))
    h.tick(tk(3))
    assert h.motions[-1] == (0.15, 0.1)         # still the last good command


def test_state_every_0_2_s_and_on_change():
    h = Harness()
    sent = []
    for k in range(0, 51):
        h.healthy(tk(k))
        st = h.tick(tk(k))
        if st is not None:
            sent.append((tk(k), st))
    assert [t for t, _ in sent] == [0.0, 0.2, 0.4, 0.6, 0.8, 1.0]
    for _, st in sent:
        assert st["armed"] is False and st["reason"] == "boot" and st["battery_v"] == 25.0
        assert set(st) == {"mode", "armed", "estop", "reason", "control_mode", "vehicle_state", "error_code",
                           "battery_v", "rc"}
        assert st["rc"] is False
    h.arm(tk(51))
    h.healthy(tk(51))
    st = h.tick(tk(51))
    assert st is not None and st["armed"] is True and st["reason"] == "armed"


def test_odom_message():
    h = Harness()
    for k in range(0, 26):
        h.healthy(tk(k), v=0.1, w=0.4)
        h.tick(tk(k))
    o = h.core.odom(tk(25), 7)
    assert o["header"] == {"timestamp": tk(25), "seq": 7, "frame_id": "wheel_odom",
                           "child_frame_id": "wheel_base_footprint"}
    q = o["pose"]["orientation"]
    assert abs(math.hypot(q["z"], q["w"]) - 1.0) < 1e-12 and abs(2 * math.atan2(q["z"], q["w"]) - 0.2) < 1e-9
    assert o["twist"]["linear"]["x"] == 0.1 and o["twist"]["angular"]["z"] == 0.4
    json.dumps(o)


def test_odom_yaw_scale_scales_the_odometry_yaw_only():
    """odom_yaw_scale multiplies the base's reported w in the odometry (integration and twist); v is untouched."""
    h = Harness({"odom_yaw_scale": 0.88})
    for k in range(0, 51):
        h.healthy(tk(k), v=0.0, w=0.5)
        h.tick(tk(k))
    h.tick(tk(50))
    assert abs(h.core.yaw - 0.44) < 1e-6                     # 1 s at 0.5 rad/s reported -> 0.44 rad
    o = h.core.odom(tk(50), 1)
    assert abs(o["twist"]["angular"]["z"] - 0.44) < 1e-12
    q = o["pose"]["orientation"]
    assert abs(2 * math.atan2(q["z"], q["w"]) - 0.44) < 1e-6
    x0, y0 = h.core.x, h.core.y
    for k in range(51, 101):
        h.healthy(tk(k), v=0.2, w=0.0)
        h.tick(tk(k))
    h.tick(tk(100))
    assert abs(math.hypot(h.core.x - x0, h.core.y - y0) - 0.2) < 1e-6    # distance as reported
    assert abs(math.atan2(h.core.y - y0, h.core.x - x0) - 0.44) < 1e-6  # along the scaled heading
    assert h.core.odom(tk(100), 2)["twist"]["linear"]["x"] == 0.2
    assert h.calls == []


def test_odom_yaw_scale_does_not_touch_commands():
    h = armed(cfg={"odom_yaw_scale": 0.88})
    h.run(1, 10)
    assert h.motions and all(abs(m[0] - 0.15) < 1e-3 and abs(m[1] - 0.1) < 1e-3 for m in h.motions[1:])  # as given


def test_run_stop_sequence_holds_zeros_then_standby():
    h = armed()
    h.run(1, 10)
    clock = {"t": tk(10)}
    sent = cn.run_stop_sequence(h.core, lambda: clock["t"], lambda s: clock.__setitem__("t", round(clock["t"] + s, 6)),
                                lambda: [], h.record)
    assert sent[-1] == cn.STANDBY and h.core.mode == "disarmed"
    assert sum(1 for f in sent if f == cn.ZERO) == 25
    h2 = Harness()
    assert cn.run_stop_sequence(h2.core, lambda: 0.0, lambda s: None, lambda: [], h2.record) == []


# --- review 2026-11-29 (Codex): the system state (0x211) is judged on its own, and the stop sequence survives errors ---

def _motion_only(h, k0, k1, cmd=True):
    """The base keeps sending 0x221 at 50 Hz, but no 0x211 (control mode, faults, battery)."""
    for k in range(k0, k1):
        h.core.on_frame(ag.MOTION_STATE_ID, ag.encode_motion_state(0.0, 0.0), tk(k))
        if cmd:
            h.cmd(tk(k), 0.15, 0.1)
        h.tick(tk(k))


def test_arm_refused_when_only_motion_feedback_is_fresh():
    # 0x221 alone says nothing about remote control, faults or the battery: no arm on a 30 s old 0x211
    h = Harness()
    h.healthy(0.0)
    _motion_only(h, 1, 1500, cmd=False)
    h.arm(tk(1500))
    assert h.calls == []
    h.tick(tk(1500))
    assert h.core.reason == "arm_refused:no_base_state" and h.core.mode == "disarmed"


def test_system_state_silent_while_armed_stops():
    # contract item 15: remote control and faults are seen in the 5 Hz 0x211; when it stops while 0x221 goes on, the
    # node stops within base_silent_s instead of driving on blind
    h = armed()
    h.run(1, 51)                                # both until t = 1.0
    _motion_only(h, 51, 110)                    # 0x221 and commands go on, 0x211 stuck at 1.0
    assert h.core.reason == "base_state_silent" and h.core.mode != "armed"
    n_moving = max(i for i, m in enumerate(h.motions) if m != (0.0, 0.0))
    assert n_moving <= 50 + 51                  # the command until t = 2.0 at most (1.0 s after the last 0x211)
    _motion_only(h, 110, 200)
    assert h.calls[-1] == "standby" and h.count("standby") == 1
    assert all(m == (0.0, 0.0) for m in h.motions[n_moving + 1:])


def test_system_state_back_after_silence_stays_disarmed():
    h = armed()
    h.run(1, 51)
    _motion_only(h, 51, 150)
    assert h.core.mode == "disarmed"
    n = len(h.calls)
    h.run(150, 200)                             # 0x211 again: nothing until an explicit arm
    assert len(h.calls) == n and h.core.mode == "disarmed"


def test_run_stop_sequence_survives_a_failing_poll():
    # the bench's poll logged every frame; a full disk made it raise and the stop sequence sent nothing
    h = armed()
    h.run(1, 10)
    clock = {"t": tk(10)}

    def bad_poll():
        raise OSError(28, "No space left on device")
    sent = cn.run_stop_sequence(h.core, lambda: clock["t"], lambda s: clock.__setitem__("t", round(clock["t"] + s, 6)),
                                bad_poll, h.record)
    assert sent[-1] == cn.STANDBY and h.core.mode == "disarmed"
    assert sum(1 for f in sent if f == cn.ZERO) == 25


def test_run_stop_sequence_falls_back_to_final_frames():
    # whatever breaks the ticking (here the first send), the last-resort zeros and standby still go out
    h = armed()
    h.run(1, 10)
    out, calls = [], {"n": 0}

    def send(frames):
        calls["n"] += 1
        if calls["n"] == 1:
            raise RuntimeError("boom")
        out.extend(frames)
    with pytest.raises(RuntimeError):
        cn.run_stop_sequence(h.core, lambda: tk(10), lambda s: None, lambda: [], send)
    assert out == [cn.ZERO, cn.ZERO, cn.ZERO, cn.STANDBY] and h.core.mode == "disarmed"


def test_odom_carries_stamp_mono():
    core = cn.TracerCore(CFG)
    o = core.odom(12.5, 7, stamp_mono=1000.25)
    assert o["header"]["stamp_mono"] == 1000.25 and o["header"]["timestamp"] == 12.5 and o["header"]["seq"] == 7
    assert o["header"]["frame_id"] == "wheel_odom" and o["header"]["child_frame_id"] == "wheel_base_footprint"


def test_motion_t_is_receive_time_of_last_0x221_only():
    h = Harness()
    assert h.core.motion_t is None
    h.core.on_frame(ag.SYSTEM_STATE_ID, ag.encode_system_state(0, 0, 25.0, 0, 0), 0.5)
    assert h.core.motion_t is None              # a 0x211 is not odometry input
    h.core.on_frame(ag.MOTION_STATE_ID, ag.encode_motion_state(0.1, 0.0), 0.7)
    h.core.on_frame(ag.SYSTEM_STATE_ID, ag.encode_system_state(0, 0, 25.0, 0, 0), 0.9)
    assert h.core.motion_t == 0.7


def test_state_rc_flag():
    """Chassis contract 1.1: rc is a boolean once the base has reported a control mode, true for the remote (3) and a
    serial controller (2), left out before the first 0x211."""
    h = Harness()
    h.core.on_frame(ag.MOTION_STATE_ID, ag.encode_motion_state(0.0, 0.0), tk(0))
    st = h.tick(tk(0))
    assert st is not None and st["control_mode"] == -1 and "rc" not in st
    for cm, rc in ((0, False), (1, False), (2, True), (3, True)):
        h.healthy(tk(1), cm=cm)
        st = h.core._state(tk(1) + 1.0)
        assert st is not None and st["rc"] is rc, (cm, st)
        h.core._last_state_t = None

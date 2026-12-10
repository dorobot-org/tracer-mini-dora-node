"""TracerCore against the real Tracer Mini: candump recordings made on the car with Dora Nav's C++ tracer_dora_node
(Plan 7 M5 checks, 2026-11-22, Orin, can_usb 500 kbit/s), cut to the frames the node reads or sends (0x111, 0x211,
0x221, 0x421; tests/data/*.candump.gz, candump -L format).

The base's own frames (0x211 at 5 Hz, 0x221 at 50 Hz) are replayed into TracerCore on the recorded clock with a
20 ms tick, as main() does (drain, then tick); arm / disarm go in at the times the C++ node acted on them (its
0x421#01, and its 0x421#00 minus stop_hold_s). What TracerCore sends is then compared with what the C++ node sent:

  t2_arm      arm, a command, disarm: one 0x421#01, the command every tick while armed, zeros for 0.5 s after the
              disarm, 0x421#00 within 40 ms of the C++ node's
  t2_rc       armed and commanded, then the remote takes over (control_mode 3): zeros from the first tick after the
              0x211 that says so, rc_override, 0x421#00 within 40 ms of the C++ node's, nothing after while the remote
              holds the car
  cablepull1  armed and commanded, the CAN cable pulled for 4 s: the command until the base's last frame is
              link_fresh_s old, then zeros, base_silent 1 s after it, and exactly one more 0x421#00 when the base is
              back (its last 0x211 said CAN mode), as the C++ node
  t6_go1      a navigation goal: every 0x111 the C++ node sent decodes within the caps and re-encodes to the same
              bytes; fed in as cmd_vel at their recorded times, TracerCore sends the same stream one tick behind at
              most; the same commands times 3 come out capped with their signs kept
(The C++ recordings t2_arm, t2_rc and cablepull1 hold only zero commands: the commands here are this test's.)
"""
import gzip
import os

from tracer_mini_node import chassis_node as cn
from tracer_mini_node.client import agilex_v2 as ag

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")
CFG = {"port": "can_usb", "max_v": 0.2, "max_w": 0.6}      # the Tracer Mini's profile caps
BASE_IDS = (ag.SYSTEM_STATE_ID, ag.MOTION_STATE_ID)
TOL_S = 0.04                                              # two ticks


def load(name):
    out = []
    with gzip.open(os.path.join(DATA, name + ".candump.gz"), "rt") as f:
        for line in f:
            ts, _iface, frame = line.split()
            cid, data = frame.split("#")
            out.append((float(ts.strip("()")), int(cid, 16), bytes.fromhex(data)))
    t0 = out[0][0]
    return [(round(t - t0, 6), cid, data) for t, cid, data in out]


def sent_by_cpp(frames, data):
    return [t for t, cid, d in frames if cid == ag.CTRL_MODE_ID and d == data]


def replay(frames, inputs, cfg=CFG):
    """Tick TracerCore every 20 ms over the recording; inputs: [(t, fn(core, t) -> frames)]. -> [(t, frame)]."""
    core = cn.TracerCore(cfg)
    base = [(t, cid, d) for t, cid, d in frames if cid in BASE_IDS]
    inputs = sorted(inputs, key=lambda x: x[0])
    sent, i, j, t = [], 0, 0, 0.0
    end = frames[-1][0]
    while t <= end:
        while i < len(base) and base[i][0] <= t:
            core.on_frame(base[i][1], base[i][2], t)
            i += 1
        while j < len(inputs) and inputs[j][0] <= t:
            sent += [(t, f) for f in inputs[j][1](core, t)]
            j += 1
        frames_out, _ = core.tick(t)
        sent += [(t, f) for f in frames_out]
        t = round(t + 0.02, 6)
    return core, sent


def arm_at(t):
    return (t, lambda c, now: c.on_arm(now, {"arm": True}))


def disarm_at(t):
    return (t, lambda c, now: c.on_arm(now, {"arm": False}) or [])


def cmd_every_tick(t_from, t_to, v, w):
    out, t = [], t_from
    while t <= t_to:
        out.append((t, lambda c, now: c.on_cmd_vel(now, {"linear": {"x": v}, "angular": {"z": w}}) or []))
        t = round(t + 0.02, 6)
    return out


def motion(sent):
    return [(t, ag.decode_motion_cmd(f[1])) for t, f in sent if f[0] == ag.MOTION_CMD_ID]


def times(sent, frame):
    return [t for t, f in sent if f == frame]


def test_fixtures_decode_as_a_tracer_mini():
    for name in ("t2_arm", "t2_rc", "cablepull1", "t6_go1"):
        frames = load(name)
        sys_ = [ag.decode_system_state(d) for _, cid, d in frames if cid == ag.SYSTEM_STATE_ID]
        assert sys_ and all(25.0 < s["battery_v"] < 30.0 for s in sys_), name
        assert {s["control_mode"] for s in sys_} <= {0, 1, 3} and {s["vehicle_state"] for s in sys_} == {0}, name
        n221 = sum(1 for _, cid, _ in frames if cid == ag.MOTION_STATE_ID)
        span = frames[-1][0] - frames[0][0]
        assert 45 < n221 / span < 55, name                       # 0x221 at 50 Hz
        assert 4 < len(sys_) / span < 6, name                     # 0x211 at 5 Hz


def test_t2_arm_then_disarm():
    frames = load("t2_arm")
    (t_arm,), (t_standby,) = sent_by_cpp(frames, cn.COMMAND_MODE[1]), sent_by_cpp(frames, cn.STANDBY[1])
    t_disarm = round(t_standby - 0.5, 2)
    core, sent = replay(frames, [arm_at(t_arm - 0.02), disarm_at(t_disarm)]
                        + cmd_every_tick(round(t_arm, 2), frames[-1][0], 0.1, 0.2))
    assert len(times(sent, cn.COMMAND_MODE)) == 1
    (mine,) = times(sent, cn.STANDBY)
    assert abs(mine - t_standby) <= TOL_S
    m = motion(sent)
    assert m[0][1] in ((0.0, 0.0), (0.1, 0.2)) and len(m) > 200  # the arm tick: the command or not yet
    assert all(vw == (0.1, 0.2) for t, vw in m[1:] if t < t_disarm)
    assert sum(1 for t, vw in m if t >= t_disarm) == 25 and all(vw == (0.0, 0.0) for t, vw in m if t >= t_disarm)
    assert max(t for t, _ in m) < mine
    assert core.mode == "disarmed" and core.reason == "disarm"


def test_t2_rc_takeover():
    frames = load("t2_rc")
    (t_arm,), (t_standby,) = sent_by_cpp(frames, cn.COMMAND_MODE[1]), sent_by_cpp(frames, cn.STANDBY[1])
    t_rc = next(t for t, cid, d in frames if cid == ag.SYSTEM_STATE_ID and ag.decode_system_state(d)["control_mode"] == 3)
    core, sent = replay(frames, [arm_at(t_arm - 0.02)] + cmd_every_tick(round(t_arm, 2), frames[-1][0], 0.1, 0.0))
    m = motion(sent)
    assert m[0][1] == (0.0, 0.0)                                  # the arm tick: no command yet
    assert all(vw == (0.1, 0.0) for t, vw in m[1:] if t < t_rc) and len(m) > 150
    assert all(vw == (0.0, 0.0) for t, vw in m if t > t_rc)      # zeros from the first tick after the 0x211
    (mine,) = times(sent, cn.STANDBY)
    assert abs(mine - t_standby) <= TOL_S and t_rc < mine <= t_rc + 0.5 + TOL_S
    assert not [t for t, f in sent if t > mine]                   # silent while the remote holds the car
    assert core.mode == "disarmed" and core.reason == "rc_override"


def test_cablepull_base_silent_then_one_standby():
    frames = load("cablepull1")
    (t_arm,) = sent_by_cpp(frames, cn.COMMAND_MODE[1])
    base = [t for t, cid, _ in frames if cid in BASE_IDS]
    gap_from, gap_to = max(((a, b) for a, b in zip(base, base[1:])), key=lambda ab: ab[1] - ab[0])
    assert gap_to - gap_from > 3.0                                # the pulled cable
    core, sent = replay(frames, [arm_at(t_arm - 0.02)] + cmd_every_tick(round(t_arm, 2), frames[-1][0], 0.1, 0.0))
    m = motion(sent)
    moving = [t for t, vw in m if vw != (0.0, 0.0)]
    assert len(moving) > 1000 and set(vw for t, vw in m if t in set(moving)) == {(0.1, 0.0)}
    assert gap_from < max(moving) <= gap_from + 0.15 + 0.02      # the command until the feedback is 0.15 s old
    assert max(t for t, _ in m) < gap_from + 1.0 + 0.5 + TOL_S   # base_silent after 1 s, 0.5 s of zeros
    standby = times(sent, cn.STANDBY)
    assert len(standby) == 2                                      # the stop's, and one when the base is back
    assert gap_from + 1.0 + 0.5 - TOL_S <= standby[0] <= gap_from + 1.0 + 0.5 + TOL_S
    assert gap_to <= standby[1] <= gap_to + TOL_S
    assert core.mode == "disarmed" and core.reason == "base_silent"


def _feed(cmds, scale=1.0):
    return [(t, (lambda v, w: lambda c, now: c.on_cmd_vel(now, {"linear": {"x": v}, "angular": {"z": w}}) or [])(
        *(scale * x for x in ag.decode_motion_cmd(d)))) for t, d in cmds]


def test_t6_goal_commands():
    frames = load("t6_go1")
    cmds = [(t, d) for t, cid, d in frames if cid == ag.MOTION_CMD_ID]
    assert sum(1 for _, d in cmds if d != cn.ZERO[1]) > 100
    for _, d in cmds:
        v, w = ag.decode_motion_cmd(d)
        assert 0.0 <= v <= 0.2 and abs(w) <= 0.6
        assert ag.encode_motion_cmd(v, w) == d
    (t_arm,) = sent_by_cpp(frames, cn.COMMAND_MODE[1])
    t_last = cmds[-1][0]
    core, sent = replay(frames, [arm_at(t_arm - 0.02)] + _feed(cmds))
    mine = [(t, f[1]) for t, f in sent if f[0] == ag.MOTION_CMD_ID and t <= t_last]
    assert len(mine) > 300
    for t, d in mine:                       # the C++ node's latest frame at or before this tick, or one tick before
        before = [dd for tt, dd in cmds if tt <= t]
        assert d in ((before[-1], before[-2] if len(before) > 1 else before[-1]) if before else (cn.ZERO[1],)), t
    core, sent = replay(frames, [arm_at(t_arm - 0.02)] + _feed(cmds, 3.0))
    big = [ag.decode_motion_cmd(f[1]) for t, f in sent if f[0] == ag.MOTION_CMD_ID and t <= t_last]
    assert all(0.0 <= v <= 0.2 and abs(w) <= 0.6 for v, w in big)
    assert max(v for v, _ in big) == 0.2 and max(abs(w) for _, w in big) == 0.6
    signs = {(ag.decode_motion_cmd(d)[1] > 0) for _, d in cmds if ag.decode_motion_cmd(d)[1] != 0}
    assert signs <= {(w > 0) for _, w in big if w != 0}


def test_replayed_car_odom_has_monotonic_stamps():
    """stamp_mono = (clock offset) + the receive time of the 0x221 the odometry integrates: strictly increasing,
    one per 0x221 of the recording."""
    frames = load("t2_arm")
    base = [(t, cid, d) for t, cid, d in frames if cid in BASE_IDS]
    core = cn.TracerCore(CFG)
    offset, i, t, stamps, recv = 1000.0, 0, 0.0, [], [t for t, cid, _ in base if cid == ag.MOTION_STATE_ID]
    while t <= frames[-1][0]:
        while i < len(base) and base[i][0] <= t:
            core.on_frame(base[i][1], base[i][2], t)
            i += 1
        core.tick(t)
        if core.motion_t is not None:
            st = offset + core.motion_t
            assert core.odom(t, 0, stamp_mono=st)["header"]["stamp_mono"] == st
            if not stamps or st != stamps[-1]:
                stamps.append(st)
        t = round(t + 0.02, 6)
    assert len(stamps) > 100 and all(b > a for a, b in zip(stamps, stamps[1:]))
    assert all(offset + core.motion_t >= offset for _ in [0]) and stamps[-1] - offset <= recv[-1] + 0.02

"""The agilex_tracer_v2 double's logic (double.fake_tracer_base.FakeTracerBase): no sockets, no clock."""
from tracer_mini_node.client import agilex_v2 as ag
from tracer_mini_node.double.fake_tracer_base import FakeTracerBase


def sys_state(out):
    return ag.decode_system_state(dict(out)[ag.SYSTEM_STATE_ID])


def test_reports_motion_and_modes():
    b = FakeTracerBase()
    assert b.on_frame(ag.CTRL_MODE_ID, ag.encode_ctrl_mode(1), 0) == [{"kind": "mode", "mode": "command"}]
    assert b.on_frame(ag.MOTION_CMD_ID, ag.encode_motion_cmd(0.1, -0.3), 0) == [{"kind": "motion", "v": 0.1, "w": -0.3}]
    out = dict(b.periodic(0.0))
    assert ag.decode_motion_state(out[ag.MOTION_STATE_ID]) == {"v": 0.1, "w": -0.3}
    assert sys_state(out.items())["control_mode"] == 1
    assert b.on_frame(ag.CTRL_MODE_ID, ag.encode_ctrl_mode(0), 0) == [{"kind": "mode", "mode": "standby"}]
    assert b.control_mode == 0


def test_rates_as_the_car():
    b = FakeTracerBase()
    n221 = n211 = 0
    for k in range(0, 1000):                    # 1 s at 1 ms
        for cid, _ in b.periodic(k / 1000.0):
            n221 += cid == ag.MOTION_STATE_ID
            n211 += cid == ag.SYSTEM_STATE_ID
    assert n221 == 50 and n211 == 5


def test_rc_override_holds_mode_3_through_standby():
    b = FakeTracerBase()
    b.on_frame(ag.CTRL_MODE_ID, ag.encode_ctrl_mode(1), 0)
    b.on_command({"cmd": "event", "name": "rc_override", "on": True}, 0)
    b.on_frame(ag.CTRL_MODE_ID, ag.encode_ctrl_mode(0), 0)     # the node's standby after rc_override
    b.on_frame(ag.CTRL_MODE_ID, ag.encode_ctrl_mode(1), 0)     # and an arm attempt
    assert sys_state(b.periodic(0.0))["control_mode"] == 3
    b.on_command({"cmd": "event", "name": "rc_override", "on": False}, 1)
    assert sys_state(b.periodic(1.0))["control_mode"] == 0


def test_events_and_not_ready():
    b = FakeTracerBase()
    b.on_command({"cmd": "event", "name": "base_fault", "on": True}, 0)
    s = sys_state(b.periodic(0.0))
    assert s["error_code"] == 1 and s["vehicle_state"] == 1
    b.on_command({"cmd": "not_ready", "name": "low_battery", "on": True}, 0)
    assert sys_state(b.periodic(1.0))["battery_v"] == 20.0
    b.on_command({"cmd": "event", "name": "base_silent", "on": True}, 0)
    assert b.periodic(2.0) == []
    assert b.on_command({"cmd": "quit"}, 0) == [{"kind": "ack", "cmd": "quit"}] and b.quit

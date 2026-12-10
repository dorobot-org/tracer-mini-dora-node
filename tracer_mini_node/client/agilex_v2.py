"""AgileX CAN protocol V2 codec for the Tracer Mini (as ugv_sdk src/protocol_v2 and Dora Nav's in-tree
modules/chassis/tracer_dora_node/double/tracer_can.py: big-endian, every frame dlc 8).

  0x111  motion command   >hhhh   linear (mm/s), angular (0.001 rad/s), lateral (0), steering (0)
  0x421  control mode     B + 7x  0 standby, 1 CAN command
  0x211  system state     >BBHHBB vehicle_state (0 ok, 1 e-stop, 2 exception), control_mode (0 standby, 1 CAN,
                                  2 UART, 3 RC), battery (0.1 V), error_code, reserved, count
  0x221  motion state     >hhhh   linear (mm/s), angular (0.001 rad/s), lateral, steering

What the Tracer Mini sends (candump on the car, 2026-11-21/22, can_usb 500 kbit/s; tests/data): 0x221 at 50 Hz,
0x211 at 5 Hz (count stays 0), 0x241 (RC) at 20 Hz, 0x251 / 0x252 (motors), 0x262, 0x311 (odometry). The remote
taking over shows as control_mode 3 in 0x211 (e.g. 211#0003011600000000: 27.8 V, RC).
"""
import math
import struct

MOTION_CMD_ID = 0x111
CTRL_MODE_ID = 0x421
SYSTEM_STATE_ID = 0x211
MOTION_STATE_ID = 0x221
RC_STATE_ID = 0x241
ODOMETRY_ID = 0x311

CONTROL_STANDBY, CONTROL_CAN, CONTROL_UART, CONTROL_RC = 0, 1, 2, 3
# Someone else drives: the remote (3, as the Tracer Mini reports it) or a serial controller (2, ugv_sdk's UART).
# The Hunter SE reports its remote as 2 (agilex-hunter-dora-node); both count as remote control here too.
RC_MODES = (CONTROL_UART, CONTROL_RC)

_CMD = struct.Struct(">hhhh")
_SYS = struct.Struct(">BBHHBB")
_ODO = struct.Struct(">ii")
_FRAME = struct.Struct("=IB3x8s")   # Linux struct can_frame, 16 bytes


def _i16(x):
    if not math.isfinite(x):
        raise ValueError("not a finite number: %r" % (x,))
    return max(-32768, min(32767, int(round(x))))


def encode_motion_cmd(v, w):
    """v m/s, w rad/s -> 0x111 data: int16 mm/s and 0.001 rad/s; lateral and steering 0 (ugv_sdk SetMotionCommand)."""
    return _CMD.pack(_i16(v * 1000), _i16(w * 1000), 0, 0)


def decode_motion_cmd(data):
    v, w, _lat, _steer = _CMD.unpack(bytes(data)[:8].ljust(8, b"\0"))
    return v / 1000.0, w / 1000.0


def encode_ctrl_mode(mode):
    return bytes([mode & 0xFF]) + bytes(7)


def decode_system_state(data):
    vs, cm, bat, err, _r, cnt = _SYS.unpack(bytes(data)[:8])
    return {"vehicle_state": vs, "control_mode": cm, "battery_v": bat / 10.0, "error_code": err, "count": cnt}


def encode_system_state(vs, cm, battery_v, err, cnt):
    return _SYS.pack(vs & 0xFF, cm & 0xFF, int(round(battery_v * 10)) & 0xFFFF, err & 0xFFFF, 0, cnt & 0xFF)


def decode_motion_state(data):
    v, w, _lat, _steer = _CMD.unpack(bytes(data)[:8])
    return {"v": v / 1000.0, "w": w / 1000.0}


def encode_motion_state(v, w):
    return _CMD.pack(_i16(v * 1000), _i16(w * 1000), 0, 0)


def decode_odometry(data):
    left, right = _ODO.unpack(bytes(data)[:8])
    return {"left_m": left / 1000.0, "right_m": right / 1000.0}


def pack_frame(can_id, data):
    data = bytes(data)
    return _FRAME.pack(can_id, len(data), data.ljust(8, b"\0"))


def unpack_frame(raw):
    can_id, dlc, data = _FRAME.unpack(raw[:16])
    return can_id & 0x1FFFFFFF, data[:dlc]

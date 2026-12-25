# ble_proto.py -- shared by robot_ble.py (on the robot) and remote.py (hand-held).
#
# One custom GATT service with two characteristics:
#   CMD  remote -> robot, written without response at ~20 Hz:
#        struct "<hhB": v (mm/s), turn (mrad/s, left +), flags (bit 0 = stop now)
#   TEL  robot -> remote, notified at ~2 Hz:
#        struct "<BBhhH": bal (0/1), drv (0/1), x (mm since arming),
#        psi (mrad, gyro heading), batt (centivolts)
# The remote keeps writing even when the stick is centred (v = turn = 0): that
# stream is the keep-alive. The robot stops if it hears nothing for CMD_TIMEOUT_MS.
#
# The UUIDs are random (not a Bluetooth SIG service); change them if two robots
# could ever be near each other, or change ROBOT_NAME.

import bluetooth
import struct

ROBOT_NAME = "BALBOT"
SVC_UUID = bluetooth.UUID("6b1e0001-4a3c-4f7e-9b0e-3c2d5a7f8e10")
CMD_UUID = bluetooth.UUID("6b1e0002-4a3c-4f7e-9b0e-3c2d5a7f8e10")
TEL_UUID = bluetooth.UUID("6b1e0003-4a3c-4f7e-9b0e-3c2d5a7f8e10")

CMD_FMT = "<hhB"
TEL_FMT = "<BBhhH"
FLAG_STOP = 0x01

# The STM32 clamps to these too (drive.c DRIVE_V_MAX, DRIVE_TURN_MAX).
V_MAX = 0.10      # m/s
TURN_MAX = 0.80   # rad/s

CMD_TIMEOUT_MS = 300   # robot: no command for this long -> stop


def pack_cmd(v, turn, stop=False):
    v = max(-V_MAX, min(V_MAX, v))
    turn = max(-TURN_MAX, min(TURN_MAX, turn))
    return struct.pack(CMD_FMT, int(v * 1000), int(turn * 1000),
                       FLAG_STOP if stop else 0)


def unpack_cmd(data):
    v, turn, flags = struct.unpack(CMD_FMT, data)
    return v / 1000.0, turn / 1000.0, bool(flags & FLAG_STOP)


def pack_tel(st):
    """st: the dict from RobotLink.status() (or None)."""
    if not st:
        return struct.pack(TEL_FMT, 0, 0, 0, 0, 0)

    def num(k):
        try:
            return float(st.get(k, 0.0))
        except (TypeError, ValueError):
            return 0.0

    def clamp16(x):
        return max(-32767, min(32767, int(x)))
    return struct.pack(TEL_FMT, int(num("bal")) & 1, int(num("drv")) & 1,
                       clamp16(num("x") * 1000), clamp16(num("psi") * 1000),
                       max(0, min(65535, int(num("batt") * 100))))


def unpack_tel(data):
    bal, drv, x, psi, batt = struct.unpack(TEL_FMT, data)
    return {"bal": bal, "drv": drv, "x": x / 1000.0, "psi": psi / 1000.0,
            "batt": batt / 100.0}

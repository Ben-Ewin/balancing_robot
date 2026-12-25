# robot_ble.py -- runs on the Pico W fitted to the robot (copy it there as main.py).
#
# Bluetooth LE peripheral: advertises as ble_proto.ROBOT_NAME, takes drive
# commands from the hand-held remote (remote.py) and passes them to the STM32
# over the PIO UART (robot_link.py). Sends a small status packet back at ~2 Hz.
#
# Files on this Pico: main.py (this file), robot_link.py, ble_proto.py, and the
# aioble library:   mpremote mip install aioble
#
# Safety, in layers:
#   - no command for ble_proto.CMD_TIMEOUT_MS (0.3 s), or the link drops -> "stop";
#   - the STM32's own watchdog stops it 0.5 s after the last "drive";
#   - the STM32 ignores drive commands unless balancing, and for 1 s after arming;
#   - speed and turn are clamped here and again on the STM32 (0.10 m/s, 0.8 rad/s).
# Onboard LED: slow blink = advertising, on = remote connected.
#
# NOT YET RUN ON HARDWARE (drafted 2026-12-25).

import asyncio
import time

import aioble
from machine import Pin

import ble_proto as P
from robot_link import RobotLink

DRIVE_PERIOD_MS = 100     # forward commands to the STM32 at 10 Hz
TEL_PERIOD_MS = 500       # status poll + notify at 2 Hz
ADV_INTERVAL_US = 250_000

led = Pin("LED", Pin.OUT)

# robot_link uses PIO state machines 0 and 1. If the CYW43 (Wi-Fi/BT) driver
# clashes with them on your firmware, try RobotLink(sm_base=4).
bot = RobotLink()

svc = aioble.Service(P.SVC_UUID)
cmd_char = aioble.Characteristic(svc, P.CMD_UUID, write=True,
                                 write_no_response=True, capture=True)
tel_char = aioble.Characteristic(svc, P.TEL_UUID, read=True, notify=True)
aioble.register_services(svc)

# shared between tasks
state = {"v": 0.0, "turn": 0.0, "last_ms": None, "conn": None}


def cmd_fresh():
    t = state["last_ms"]
    return t is not None and time.ticks_diff(time.ticks_ms(), t) < P.CMD_TIMEOUT_MS


async def rx_task():
    """Store each command the remote writes."""
    while True:
        try:
            _conn, data = await cmd_char.written()
            v, turn, stop = P.unpack_cmd(data)
        except Exception as e:
            print("rx:", e)               # wrong length, ...: ignore it
            continue
        if stop:
            v = turn = 0.0
        state["v"], state["turn"] = v, turn
        state["last_ms"] = time.ticks_ms()


async def drive_task():
    """Forward the latest command at 10 Hz; stop once when it goes stale."""
    stopped = True
    while True:
        try:
            if state["conn"] is not None and cmd_fresh():
                bot.drive(state["v"], state["turn"])
                stopped = False
            elif not stopped:
                bot.stop()
                stopped = True
        except Exception as e:
            print("drive:", e)
            stopped = False               # retry the stop next tick
        await asyncio.sleep_ms(DRIVE_PERIOD_MS)


async def tel_task():
    while True:
        await asyncio.sleep_ms(TEL_PERIOD_MS)
        try:
            st = bot.status()
        except Exception as e:
            print("status:", e)
            continue
        if st is None:
            continue                       # garbled line: keep the last value
        # readable value; send_update also notifies a subscribed client
        # (the remote reads it instead: notify(conn) did not arrive, 2026-12-25)
        try:
            tel_char.write(P.pack_tel(st), send_update=True)
        except Exception as e:
            print("tel write:", e)


async def link_task():
    """Advertise, hold the connection, repeat."""
    while True:
        try:
            await _one_connection()
        except Exception as e:
            print("link:", e)
            state["conn"] = None
            state["last_ms"] = None
            await asyncio.sleep_ms(500)


async def _one_connection():
    led.off()
    blink = asyncio.create_task(_blink())
    try:
        conn = await aioble.advertise(ADV_INTERVAL_US, name=P.ROBOT_NAME,
                                      services=[P.SVC_UUID])
    finally:
        blink.cancel()
    print("remote connected:", conn.device)
    state["conn"] = conn
    led.on()
    try:
        await conn.disconnected(timeout_ms=None)
    finally:
        print("remote disconnected")
        state["conn"] = None
        state["last_ms"] = None            # drive_task sends "stop"


async def _blink():
    while True:
        led.toggle()
        await asyncio.sleep_ms(500)


async def main():
    for _ in range(10):
        if bot.ping():
            print("STM32 link up")
            break
        print("no answer from the STM32 yet")
        await asyncio.sleep_ms(500)
    bot.stop()
    await asyncio.gather(rx_task(), drive_task(), tel_task(), link_task())


try:
    asyncio.run(main())
finally:
    bot.stop()
    led.off()

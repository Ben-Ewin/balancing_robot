# remote.py -- runs on the hand-held Pico W (copy it there as main.py).
#
# Bluetooth LE central: finds the robot (ble_proto.ROBOT_NAME), connects, and
# writes a drive command at 20 Hz from either an analog joystick or four
# arrow buttons. Prints the robot's status when it arrives (USB serial).
#
# Files on this Pico: main.py (this file), ble_proto.py, and aioble:
#     mpremote mip install aioble
#
# Wiring (change the pin numbers below to suit):
#   INPUT = "buttons": four push buttons from GP2..GP5 to GND (internal pull-ups)
#       GP2 forward, GP3 back, GP4 left, GP5 right.
#   INPUT = "joystick": a 2-axis analog stick (two 10k pots), its +V pin to 3V3
#       (pin 36, NOT 5 V: the ADC reads 0-3.3 V), GND to AGND (pin 33), X to
#       GP26/ADC0 (pin 31), Y to GP27/ADC1 (pin 32), the stick's push switch
#       (SW) to GP22 (pin 29). Keep the stick centred at power-up: that sets
#       the zero. See README section 8.2 for the full table.
#   Either way, a push button from GP15 (pin 20) to GND is STOP; in joystick
#   mode pressing the stick in (SW) is STOP too; holding it in for 2 s also
#   re-zeroes the stick (let it centre first). A stop is sent as a stop flag;
#   hold it to keep the robot stopped.
# Onboard LED: fast blink = scanning, slow blink = connected but the robot is
# not balancing, on = connected and balancing.
#
# NOT YET RUN ON HARDWARE (drafted 2026-12-25).

import asyncio
import time

import aioble
from machine import ADC, Pin

import ble_proto as P

INPUT = "joystick"         # or "buttons"

V_CMD = 0.08               # m/s at full stick / button (robot max 0.10)
TURN_CMD = 0.6             # rad/s at full stick / button (robot max 0.8)
SEND_PERIOD_MS = 50        # 20 Hz: the robot stops after 0.3 s of silence
TEL_PERIOD_MS = 500        # read the robot's status every 0.5 s
DEADZONE = 0.08            # joystick: fraction of full travel ignored at centre
SWAP_XY = True             # joystick: this module's VRx is forward/back (tested 2026-12-25)
INVERT_X = False           # joystick: flip if left/right come out reversed
INVERT_Y = False           # joystick: flip if forward/back come out reversed
# Resting readings of this stick (2026-12-25: GP26 30480-30850, GP27 29720-30090).
# A power-up zero further than CENTRE_TOL from these is refused (the stick was
# being touched: floor drive 1 got a zero ~6000 counts off -> a steady right turn).
CENTRE_DEFAULT = (30700, 29900)   # (GP26, GP27)
CENTRE_TOL = 3000
REZERO_HOLD_MS = 2000      # hold the stick pressed in (centred) this long to re-zero

led = Pin("LED", Pin.OUT)
stop_btn = Pin(15, Pin.IN, Pin.PULL_UP)
stick_sw = Pin(22, Pin.IN, Pin.PULL_UP)   # joystick push switch (SW)

if INPUT == "buttons":
    b_fwd = Pin(2, Pin.IN, Pin.PULL_UP)
    b_back = Pin(3, Pin.IN, Pin.PULL_UP)
    b_left = Pin(4, Pin.IN, Pin.PULL_UP)
    b_right = Pin(5, Pin.IN, Pin.PULL_UP)
else:
    ax = ADC(26)
    ay = ADC(27)


def measure_centre():
    """Average the stick at rest; refuse a zero that is far from CENTRE_DEFAULT."""
    cx = sum(ax.read_u16() for _ in range(32)) / 32
    cy = sum(ay.read_u16() for _ in range(32)) / 32
    if abs(cx - CENTRE_DEFAULT[0]) > CENTRE_TOL or abs(cy - CENTRE_DEFAULT[1]) > CENTRE_TOL:
        print("stick not centred (%d, %d): using the default zero" % (cx, cy))
        return CENTRE_DEFAULT
    print("stick zero (%d, %d)" % (cx, cy))
    return cx, cy


if INPUT == "joystick":
    x0, y0 = measure_centre()


def _axis(raw, centre):
    """Map a raw ADC reading to -1..1, with a deadzone."""
    span = (65535 - centre) if raw >= centre else centre
    a = (raw - centre) / span if span else 0.0
    if abs(a) < DEADZONE:
        return 0.0
    a = (abs(a) - DEADZONE) / (1.0 - DEADZONE) * (1 if a > 0 else -1)
    return max(-1.0, min(1.0, a))


_press_ms = None
_rezeroed = False


def read_input():
    """(v m/s, turn rad/s, stop)"""
    global x0, y0, _press_ms, _rezeroed
    stop = stop_btn.value() == 0 or (INPUT == "joystick" and stick_sw.value() == 0)
    if INPUT == "joystick":
        # press and hold the stick (let it centre first) for REZERO_HOLD_MS: re-zero.
        # Pressing is a stop anyway, so this never moves the robot.
        if stick_sw.value() == 0:
            now = time.ticks_ms()
            if _press_ms is None:
                _press_ms = now
            elif not _rezeroed and time.ticks_diff(now, _press_ms) > REZERO_HOLD_MS:
                x0, y0 = measure_centre()
                _rezeroed = True               # once per press
        else:
            _press_ms = None
            _rezeroed = False
    if INPUT == "buttons":
        fwd = (b_fwd.value() == 0) - (b_back.value() == 0)
        left = (b_left.value() == 0) - (b_right.value() == 0)
        return fwd * V_CMD, left * TURN_CMD, stop
    x = _axis(ax.read_u16(), x0)
    y = _axis(ay.read_u16(), y0)
    if SWAP_XY:
        x, y = y, x     # tested: forward raises GP26 (-> v +), left lowers GP27 (-> turn +)
    if INVERT_X:
        x = -x
    if INVERT_Y:
        y = -y
    # stick right = turn right = negative yaw rate (left is +)
    return y * V_CMD, -x * TURN_CMD, stop


async def find_robot():
    while True:
        async with aioble.scan(5000, interval_us=30000, window_us=30000,
                               active=True) as scanner:
            async for result in scanner:
                if result.name() == P.ROBOT_NAME or P.SVC_UUID in result.services():
                    return result.device
        print("robot not found, scanning again")


async def led_task(status):
    while True:
        if not status["connected"]:
            led.toggle()
            await asyncio.sleep_ms(100)
        elif not status["bal"]:
            led.toggle()
            await asyncio.sleep_ms(500)
        else:
            led.on()
            await asyncio.sleep_ms(100)


async def tel_task(tel, status):
    # Polls the status value with a read every TEL_PERIOD_MS. (Notifications from
    # the robot did not arrive in the first test, 2026-12-25; reads did.)
    while True:
        await asyncio.sleep_ms(TEL_PERIOD_MS)
        try:
            st = P.unpack_tel(await tel.read(timeout_ms=500))
        except Exception:
            continue
        status["bal"] = st["bal"]
        print("bal=%d drv=%d x=%.3f m psi=%.2f rad batt=%.2f V" %
              (st["bal"], st["drv"], st["x"], st["psi"], st["batt"]))


async def session(device, status):
    conn = await device.connect(timeout_ms=3000)
    try:
        svc = await conn.service(P.SVC_UUID)
        cmd = await svc.characteristic(P.CMD_UUID)
        tel = await svc.characteristic(P.TEL_UUID)
        status["connected"] = True
        print("connected")
        t = asyncio.create_task(tel_task(tel, status))
        try:
            while conn.is_connected():
                v, turn, stop = read_input()
                await cmd.write(P.pack_cmd(v, turn, stop), response=False)
                await asyncio.sleep_ms(SEND_PERIOD_MS)
        finally:
            t.cancel()
    finally:
        status["connected"] = False
        status["bal"] = 0
        try:
            await conn.disconnect()
        except Exception:
            pass
        print("disconnected")


async def main():
    status = {"connected": False, "bal": 0}
    asyncio.create_task(led_task(status))
    while True:
        print("scanning for", P.ROBOT_NAME)
        device = await find_robot()
        try:
            await session(device, status)
        except Exception as e:          # dropped mid-connect, out of range, ...
            print("link error:", e)
        await asyncio.sleep_ms(500)


asyncio.run(main())

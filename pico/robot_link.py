# robot_link.py -- MicroPython (Raspberry Pi Pico W) side of the drive link.
#
# Wiring (on the PCB): Pico GP10 <- STM32 PA9 (USART1 TX)
#                      Pico GP11 -> STM32 PA10 (USART1 RX)
# GP10/GP11 are not hardware-UART TX/RX pins on the RP2040 (they are UART1's
# CTS/RTS), so this runs a UART on two PIO state machines instead. 38400 8N1,
# the same as PICO_BAUD in stm32code_3429469/src/pico_link.c.
#
# Protocol (text lines, see src/drive.c):
#     drive <v m/s> <turn rad/s>   ->  "ok"     (lasts 0.5 s: repeat it)
#     stop                         ->  "ok"
#     status                       ->  "status bal=.. drv=.. v=.. turn=.. ..."
#     ping                         ->  "pong"
# The robot ignores drive commands unless it is balancing, and for 1 s after
# it arms. Limits on the robot: 0.10 m/s, 0.8 rad/s.
#
# Use:
#     from robot_link import RobotLink
#     bot = RobotLink()
#     bot.ping()                 # True if the STM32 answers
#     bot.drive(0.05, 0.0)       # call at ~10 Hz while driving
#     bot.stop()
#     bot.status()               # dict, or None

import time
import rp2
from machine import Pin

BAUD = 38400
STATUS_FIELDS = 14   # fields in the STM32's status line (drive.c drive_status)
RX_PIN = 10   # from STM32 PA9
TX_PIN = 11   # to   STM32 PA10


@rp2.asm_pio(sideset_init=rp2.PIO.OUT_HIGH, out_init=rp2.PIO.OUT_HIGH,
             out_shiftdir=rp2.PIO.SHIFT_RIGHT)
def _uart_tx():
    # (from the MicroPython rp2 examples, pio_uart_tx.py) 8 cycles per bit
    pull()
    set(x, 7).side(0)[7]          # start bit
    label("bitloop")
    out(pins, 1)[6]               # 8 data bits, LSB first
    jmp(x_dec, "bitloop")
    nop().side(1)[6]              # stop bit


@rp2.asm_pio(in_shiftdir=rp2.PIO.SHIFT_RIGHT, fifo_join=rp2.PIO.JOIN_RX)
def _uart_rx():
    # (from pio_uart_rx.py, without the blocking IRQ on a framing error, so a
    # glitch while the STM32 resets cannot stall the state machine)
    label("start")
    wait(0, pin, 0)               # start bit
    set(x, 7)[10]                 # to the middle of bit 0
    label("bitloop")
    in_(pins, 1)
    jmp(x_dec, "bitloop")[6]
    jmp(pin, "good_stop")
    wait(1, pin, 0)               # framing error / break: wait for idle, drop it
    jmp("start")
    label("good_stop")
    push(block)


class RobotLink:
    def __init__(self, rx_pin=RX_PIN, tx_pin=TX_PIN, baud=BAUD, sm_base=0):
        rx = Pin(rx_pin, Pin.IN, Pin.PULL_UP)
        tx = Pin(tx_pin, Pin.OUT, value=1)
        self._tx = rp2.StateMachine(sm_base, _uart_tx, freq=8 * baud,
                                    sideset_base=tx, out_base=tx)
        self._rx = rp2.StateMachine(sm_base + 1, _uart_rx, freq=8 * baud,
                                    in_base=rx, jmp_pin=rx)
        self._tx.active(1)
        self._rx.active(1)
        self._buf = bytearray()

    # -- low level --------------------------------------------------------
    def write_line(self, s):
        for c in s:
            self._tx.put(ord(c))
        self._tx.put(10)

    def _poll(self):
        while self._rx.rx_fifo():
            self._buf.append(self._rx.get() >> 24)

    def read_line(self, timeout_ms=50):
        """Next reply line (str), or None after timeout_ms."""
        t0 = time.ticks_ms()
        while True:
            self._poll()
            i = self._buf.find(b"\n")
            if i >= 0:
                # MicroPython ignores decode()'s errors= and raises on a bad byte,
                # so drop anything non-ASCII (a glitch on the line) first
                raw = bytes(b for b in self._buf[:i] if 32 <= b < 127)
                line = raw.decode().strip()
                self._buf = self._buf[i + 1:]
                return line
            if time.ticks_diff(time.ticks_ms(), t0) > timeout_ms:
                return None

    def _cmd(self, s, timeout_ms=50):
        self._buf = bytearray()          # drop stale replies
        self.write_line(s)
        return self.read_line(timeout_ms)

    # -- commands ---------------------------------------------------------
    def ping(self):
        return self._cmd("ping") == "pong"

    def drive(self, v_mps, turn_rps):
        """Forward speed (m/s) and yaw rate (rad/s, left +). Repeat within 0.5 s."""
        return self._cmd("drive %.3f %.3f" % (v_mps, turn_rps)) == "ok"

    def stop(self):
        return self._cmd("stop") == "ok"

    def status(self):
        line = self._cmd("status", timeout_ms=100)
        if not line or not line.startswith("status"):
            return None
        # The PIO receiver drops a byte now and then (~3% of status lines,
        # 2026-12-25), so accept a line only if every field parses.
        out = {}
        for kv in line.split()[1:]:
            k, _, v = kv.partition("=")
            try:
                out[k] = float(v)
            except ValueError:
                return None
        return out if len(out) == STATUS_FIELDS else None

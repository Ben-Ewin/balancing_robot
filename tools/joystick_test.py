"""joystick_test.py -- joystick-style drive bursts over the ST-Link serial link.

Run on the PC while the robot is balancing (cable held up), with a capture
(`cat <port> > logs/<name>.txt`) already running in another shell: this script
only writes. Sequence: hold 2 s, forward 1.5 s, stop 3 s, back 1.5 s, stop 3 s,
left 0.5 rad/s 2 s, stop 3 s, right 2 s, stop 3 s, forward 1 s, back 1 s,
stop 4 s. `drive` is repeated at 10 Hz (the robot's watchdog is 0.5 s) and
`status` is requested at 2 Hz. Used for the 2026-12-25 joystick tests
(logs/2026-12-25_standz_repeat_serial.txt).

    python3 tools/joystick_test.py [port]
"""
import sys
import time

PORT = (sys.argv[1] if len(sys.argv) > 1 else
        '/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_0668FF3833584B3043111228-if02')
V, W = 0.05, 0.5          # m/s, rad/s
SEQ = [(2.0, 0, 0, 'hold'), (1.5, V, 0, 'fwd'), (3.0, 0, 0, 'stop'),
       (1.5, -V, 0, 'back'), (3.0, 0, 0, 'stop'),
       (2.0, 0, W, 'left'), (3.0, 0, 0, 'stop'), (2.0, 0, -W, 'right'), (3.0, 0, 0, 'stop'),
       (1.0, V, 0, 'fwd'), (1.0, -V, 0, 'back'), (4.0, 0, 0, 'stop')]

with open(PORT, 'w') as f:
    def send(s):
        f.write(s + '\n')
        f.flush()
    t0 = time.time()
    for dur, v, turn, name in SEQ:
        print(f"{time.time() - t0:5.1f} {name}", flush=True)
        end = time.time() + dur
        k = 0
        if v == 0 and turn == 0:
            send('stop')
        while time.time() < end:
            if v or turn:
                send(f'drive {v} {turn}')
            if k % 5 == 0:
                send('status')
            k += 1
            time.sleep(0.1)
    send('stop')

"""capture_poll.py -- serial capture that also polls `status` at 2 Hz.

    python3 tools/capture_poll.py <port> <logfile> [seconds=900]

Keeps the port open for the whole run, so (unlike `cat` plus a separate
`printf status > port` loop) closing the writer cannot hang up the line and end
the capture. Appends everything received (status lines and any LOG_BEGIN ..
LOG_END dump) to <logfile>. Used for the remote floor drives on 2026-12-25/26.
After a tip, wait for LOG_END in the file (~10 s) before stopping it.
"""
import sys
import time

import serial

port, path = sys.argv[1], sys.argv[2]
dur = float(sys.argv[3]) if len(sys.argv) > 3 else 900.0
s = serial.Serial(port, 115200, timeout=0.05)
with open(path, 'ab', buffering=0) as f:
    t0 = time.time()
    nxt = t0
    while time.time() - t0 < dur:
        if time.time() >= nxt:
            s.write(b'status\n')
            nxt += 0.5
        b = s.read(512)
        if b:
            f.write(b)

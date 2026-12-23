# main.py -- example drive script for the Pico W (MicroPython).
#
# Copy robot_link.py and this file to the Pico. It waits until the robot is
# balancing, then drives a short, slow pattern and stops. Replace the pattern
# with your own control input (Wi-Fi, Bluetooth, a gamepad, ...): the only
# rule is to call bot.drive() at least every 0.5 s while moving, or the robot
# stops by itself.

import time
from robot_link import RobotLink

bot = RobotLink()

while not bot.ping():
    print("no answer from the STM32 yet")
    time.sleep(1)
print("link up")

# wait until it is balancing (and past its 1 s arming hold)
while True:
    s = bot.status()
    if s and s.get("bal") == 1:
        break
    time.sleep(0.2)
time.sleep(2)

PATTERN = [            # (seconds, v m/s, turn rad/s)
    (3.0, 0.05, 0.0),  # forward 15 cm
    (2.0, 0.0, 0.0),   # hold
    (3.0, 0.0, 0.5),   # turn ~86 deg left on the spot
    (2.0, 0.0, 0.0),
    (3.0, -0.05, 0.0), # back 15 cm
]
for dur, v, turn in PATTERN:
    t_end = time.ticks_add(time.ticks_ms(), int(dur * 1000))
    while time.ticks_diff(t_end, time.ticks_ms()) > 0:
        bot.drive(v, turn)
        time.sleep(0.1)
bot.stop()
print("done:", bot.status())

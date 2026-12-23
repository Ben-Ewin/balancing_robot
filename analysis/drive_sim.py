#!/usr/bin/env python3
"""Driving at a commanded speed: how fast before push recovery suffers?
(2026-12-24)

Run:  python3 analysis/drive_sim.py      (numpy only)

Plant, inner loop and moving target as in moving_target_sim.py (backlash
b = 0.019, real-volt motor, U_MAX 9). The drive layer's speed mode is modelled
as the firmware does it: while a speed v is commanded, the target's desired
speed is v instead of the trapezoid to ctrl_goal (still at most A_REF of
acceleration, and held at 0 while the robot is busy recovering); when the
command ends, ctrl_goal is set to where the target can stop.

Test: cruise at v, then replay run 4-4's push 3 (the biggest recovered on the
robot) scaled by g, both along and against the motion. Report the largest g
that survives. From rest the limit is about 0.65 (moving_target_sim.py).
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import moving_target_sim as mt  # noqa: E402

T = mt.T


class Drive(mt.Moving):
    """Moving target plus the firmware's speed mode."""

    def __init__(self, v_cmd=0.0, t_on=1.0, t_off=None, aref=1.5, **kw):
        super().__init__(aref=aref, **kw)
        self.v_cmd, self.t_on, self.t_off = v_cmd, t_on, t_off
        self.was_on = False

    def step(self, phi, th, thd, t):
        on = t >= self.t_on and (self.t_off is None or t < self.t_off)
        if self.was_on and not on:     # stop: goal = where the target can stop
            self.goal = self.pref + np.sign(self.wref) * self.wref**2 / (2 * self.aref)
        self.was_on = on
        if on:
            self.goal = self.pref + np.sign(self.v_cmd) * 1e3   # trapezoid -> cruise
            self.vref = abs(self.v_cmd)
        return super().step(phi, th, thd, t)


def survives(v, gain, t_push=6.0):
    rt, rd = mt.push_profile()
    a, b = mt.PUSH_WIN[2]
    m = (rt >= a) & (rt < b)
    d = np.r_[np.zeros(int(t_push / T)), rd[m]]
    o = mt.run(Drive(v_cmd=v), t_push + 6.0, replay=(None, d, 0.0, gain))
    return abs(o[-1, 1]) <= 0.6, o


def max_gain(v, sign):
    lo, hi = 0.0, 1.5
    for _ in range(9):
        g = (lo + hi) / 2
        ok, _ = survives(v, sign * g)
        lo, hi = (g, hi) if ok else (lo, g)
    return lo


def main():
    print("cruise v (rad/s, cm/s) | largest push-3 scale survived: along / against the motion"
          " | max |wc| cruising")
    for v in (0.0, 1.5, 3.0, 4.5, 6.0):
        ok, o = survives(v, 0.0)
        cruise = np.abs(o[:, 3]).max()
        ga = max_gain(v, +1) if v > 0 else max_gain(0.0, +1)
        gb = max_gain(v, -1) if v > 0 else max_gain(0.0, -1)
        print(f"  {v:3.1f} ({v * mt.R_WHEEL * 100:4.1f} cm/s){'' if ok else ' FELL'}"
              f"   {ga:.2f} / {gb:.2f}   wc {cruise:.1f}")
    # stopping from cruise: overshoot of the stop point
    for v in (3.0, 4.5):
        c = Drive(v_cmd=v, t_on=1.0, t_off=6.0)
        o = mt.run(c, 14.0)
        t, th, thd, u, phi, pref = o.T
        print(f"  stop from {v} rad/s at 6 s: target stops at {c.goal:+.2f} rad, robot ends "
              f"{phi[-1]:+.2f} ({(phi[-1] - c.goal) * mt.R_WHEEL * 1000:+.0f} mm), "
              f"max |theta| {np.abs(th).max():.3f}")


if __name__ == "__main__":
    main()

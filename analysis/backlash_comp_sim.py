#!/usr/bin/env python3
"""Backlash inversion for the balancing robot: does it calm the limit cycle?
(2026-12-23)

Run:  python3 analysis/backlash_comp_sim.py      (numpy only)

Plant and controller as in moving_target_sim.py: the real-volt motor and inner
PI loop, motor-side encoder, gearbox backlash of half-width b between motor and
wheel, the moving-target accel-input LQR, 200 Hz.

Compensation (what the firmware would do, per tick, after the controller):
  * side = sign of the last wc excursion beyond +/-BL_HYS (hysteresis, so wc
    noise near 0 does not toggle it).
  * On each change of side: owe 2*bc of extra motor travel in the new
    direction (bc on the very first engagement).
  * Pay it off at up to +/-rate rad/s on top of wc: u = wc + extra.
  * phi_fix: the encoder is on the motor, so the extra travel shows up in phi
    although the wheel does not move. With phi_fix the controller sees
    phi - (travel paid so far), i.e. an estimate of the wheel angle.

The measured play gives b = 0.019 rad, but at that b the model's cycle is
only about 1/5 of the robot's. So every setting is also tried on plants with
more backlash (b = 0.04, 0.06), to check that a given bc is safe when the true
dead zone is larger than measured (bc < b) as well as when it is smaller.

Sim result: helps whenever bc <= b (about 30% at b = 0.06 with bc = 0.015);
overcompensating (bc > b) makes the sway 2-3x worse. Rate 3 rad/s works as
well as 6.

HARDWARE RESULT (run 4-9, 2026-12-23,
logs/2026-12-23_2355_accelLQR-v2_backlash015_41s.txt): bc = 0.015 DOUBLED the
sway (theta p-p 0.057 vs 0.025-0.028; theta_dot std 0.23 vs 0.10; wc reversals
6.5/s vs 2.5-2.8/s). Each kick jolted the body and reversed wc again, which is
what overcompensating looks like. So the dead zone that matters at a reversal is
below ~0.01 rad, which in this model gives only a small part of the sway:
backlash is probably not the main cause. BL_B is 0 (off) in controller.c.
"""
import os
import sys
from collections import deque

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import moving_target_sim as mt  # noqa: E402

T = mt.T


def run(b=0.019, bc=0.0, rate=6.0, hys=0.05, phi_fix=True, tsim=30.0, dsub=10,
        seed=0, gn=0.01, tw=0.02):
    rng = np.random.default_rng(seed)
    ctrl = mt.Moving()
    dt = T / dsub
    th, thd, wm, am, aw, ww = 0.01, 0.0, 0.0, 0.0, 0.0, 0.0
    cnt_prev, integ = 0, 0.0
    buf = deque([(0.01, 0.0)] * 2, maxlen=2)
    side, first, owed, paid = 0, True, 0.0, 0.0
    out = []
    for k in range(int(tsim / T)):
        cnt = int(np.floor(am / mt.QENC))
        wmeas = (cnt - cnt_prev) * mt.QENC / T
        cnt_prev = cnt
        phi = cnt * mt.QENC
        buf.append((th, thd))
        thm, thdm = buf[0]
        thdm += rng.normal(0, gn)
        wc, _ = ctrl.step(phi - paid if phi_fix else phi, thm, thdm, k * T)
        # backlash inversion
        new = side
        if wc > hys:
            new = 1
        elif wc < -hys:
            new = -1
        if new != side and bc > 0:
            owed += new * (bc if first else 2 * bc)
            first = False
        side = new
        extra = np.clip(owed / T, -rate, rate) if bc > 0 else 0.0
        owed -= extra * T
        paid += extra * T
        u = wc + extra
        # inner loop and motor, as in moving_target_sim.run
        err = u - wmeas
        integ = np.clip(integ + mt.KI_V * err * T, -12, 12)
        V = mt.KW_FF * u + mt.KP_V * err + integ
        if abs(u) > 0.02:
            V += mt.V_FF * np.sign(u)
        V = np.clip(V, -12, 12)
        for _ in range(dsub):
            sg = np.sign(wm) if wm != 0 else np.sign(V)
            fr = mt.VC_TRUE * sg if (wm != 0 or abs(V) > mt.VC_TRUE) else V
            wm += (V - fr - mt.KW_TRUE * wm) / (mt.KW_TRUE * mt.TAU) * dt
            am += wm * dt
            gap = am - aw
            if abs(gap) < b:
                wwn = ww - ww * dt / tw
                aw += wwn * dt
            else:
                wwn = wm
                aw = am - np.sign(gap) * b
            wd = (wwn - ww) / dt
            ww = wwn
            thd += (mt.LAM**2 * th - mt.C * wd) * dt
            th += thd * dt
        out.append((k * T, th, u, phi, aw))
        if abs(th) > 0.6:
            break
    return np.array(out)


def summ(o):
    if abs(o[-1, 1]) > 0.6:
        return f"FELL at {o[-1, 0]:.1f} s"
    s = o[o[:, 0] >= 15.0]
    th, u, aw = s[:, 1], s[:, 2], s[:, 4]
    return (f"th p-p {np.ptp(th):.4f}  u ({u.min():+.2f},{u.max():+.2f})  "
            f"wheel p-p {np.ptp(aw) * mt.R_WHEEL * 1000:4.1f} mm  "
            f"wheel drift {aw[-1] * mt.R_WHEEL * 1000:+5.1f} mm")


def main():
    print("Robot (runs 4-6..4-8, no comp): th p-p ~0.025, period 0.65-0.7 s\n")
    for b in (0.019, 0.04, 0.06):
        print(f"== plant b = {b} ==")
        print(f"  no comp                     {summ(run(b=b))}")
        for bc in (0.010, 0.015, 0.019, 0.025, 0.03):
            print(f"  bc {bc:.3f} phi_fix          {summ(run(b=b, bc=bc))}")
        for bc in (0.015,):
            print(f"  bc {bc:.3f} no phi_fix       {summ(run(b=b, bc=bc, phi_fix=False))}")
            print(f"  bc {bc:.3f} rate 3           {summ(run(b=b, bc=bc, rate=3.0))}")
        print()
    print("seed check, b = 0.04, bc 0.015:",
          [summ(run(b=0.04, bc=0.015, seed=s)).split('  ')[0] for s in (1, 2, 3)])


if __name__ == "__main__":
    main()

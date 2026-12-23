#!/usr/bin/env python3
"""Moving-target position loop for the accel-input LQR v2 (2026-12-23).

Question: run 4-4 (logs/2026-12-23_1619_accelLQR-v2_umax9_pushes.txt) survived
three pushes but fell on the way back: the phi and int(phi) terms asked for
more return speed than U_MAX = 9 rad/s while the robot leaned back. Does a
moving target fix that, and is the same structure fit for driving?

Run:  python3 analysis/moving_target_sim.py         (numpy only)

Controllers compared (same LQR gains K_V2, same 200 Hz loop):
  fixed   : firmware as flashed in run 4-4 (target fixed at phi = 0, Z_MAX 20).
  clamp   : phi error clamped to +/-2 rad, Z_MAX 5 (the first proposal).
  moving  : a target (phi_ref, w_ref) that
              - slides with the robot so |phi - phi_ref| <= E_MAX,
              - is held still while the robot is "busy" recovering
                (|theta_dot| > 0.5 rad/s or |wc - w_ref| > 4 rad/s, plus 0.5 s),
              - otherwise drives to the goal with a speed limit V_REF and an
                acceleration limit A_REF (trapezoidal profile),
              - and the controller tracks it with feed-forward:
                a = a_ref - K (x - x_ref),  x_ref = [phi_ref, w_ref, c*a_ref/lam^2, 0, z]
            int(phi) integrates the error only while not busy and not sliding.

Plant: the backlash model from limit_cycle_backlash.py (b = 0.019 rad, as hand
measured), with the real-volt motor fit V = 0.848 w + 1.87 and the firmware's
inner PI loop. Pushes are replayed from run 4-4: the disturbance tilt
acceleration  d = theta_ddot - lam^2 theta + c w_dot  estimated from the log
inside each push window (push 3 was ~30 rad/s^2 for ~0.07 s).

Findings (2026-12-23, sim only -- not yet on hardware)
  * Push capacity from standing still is the same for all three controllers
    (~0.65x push 3): it is set by U_MAX, not by the position loop. Push 3 sits
    at the limit; the robot survived it because it was already rolling back.
  * The run-back (Test B) reproduces run 4-4's fall: fixed gains with int(phi)
    +12, starting 7.6 rad (26 cm) out, saturate at -9 for 0.7 s and fall at
    1.5 s. The clamp survives (6.5 cm undershoot); the moving target survives
    with max |wc| 3.5, 1.5 cm undershoot, home in 5 s.
  * Back-to-back pushes (Test C) depend on timing -- results jump between
    settings -- so they don't separate the controllers reliably.
  * Driving 7.2 rad (25 cm) with the moving target: 5-17 cm/s, max tilt
    <= 0.022 rad, wheels <= 5.8 rad/s, overshoot 0.3-2 cm. Normal balancing is
    unchanged.
  (Distances were first quoted with r = 0.0695 m, about 2x too large: the wheel
  DIAMETER is 68.5 mm, measured 2026-12-23. The dynamics are in wheel radians,
  so only the cm labels changed.)
"""
import os
import numpy as np
from collections import deque

T = 0.005
QENC = 2 * np.pi / 1974
K = np.array([-2.724801, -3.212271, -674.112661, -103.600294, -1.0])
LAM, C = 6.5, 0.18
U_MAX = 9.0
R_WHEEL = 0.03425         # m, measured (68.5 mm diameter), 2026-12-23

# Motor / inner loop (real volts, motor.c as flashed)
KW_TRUE, VC_TRUE, TAU = 0.848, 1.87, 0.010
KW_FF, V_FF = 0.848, 1.87
VS = 12.38 / 21.2
KP_V, KI_V = 1.5 * VS, 15.0 * VS


class Fixed:
    name = "fixed (as flashed)"

    def __init__(self, zmax=20.0, emax=None):
        self.zmax, self.emax, self.z, self.wc = zmax, emax, 0.0, 0.0

    def step(self, phi, th, thd, t):
        e = phi if self.emax is None else np.clip(phi, -self.emax, self.emax)
        self.z = np.clip(self.z + T * e, -self.zmax, self.zmax)
        a = -(K @ [e, self.wc, th, thd, self.z])
        self.wc = np.clip(self.wc + a * T, -U_MAX, U_MAX)
        return self.wc, 0.0


class Clamp(Fixed):
    name = "clamp (phi +/-2, Z_MAX 5)"

    def __init__(self):
        super().__init__(zmax=5.0, emax=2.0)


class Moving:
    name = "moving target"

    def __init__(self, emax=2.0, vref=1.5, aref=1.5, zmax=20.0,
                 thd_busy=0.5, w_busy=4.0, hold=0.5):
        self.emax, self.vref, self.aref, self.zmax = emax, vref, aref, zmax
        self.thd_busy, self.w_busy, self.hold = thd_busy, w_busy, hold
        self.goal = 0.0
        self.pref, self.wref, self.z, self.wc = 0.0, 0.0, 0.0, 0.0
        self.busy_t = 0.0

    def step(self, phi, th, thd, t):
        busy_now = abs(thd) > self.thd_busy or abs(self.wc - self.wref) > self.w_busy
        self.busy_t = self.hold if busy_now else max(0.0, self.busy_t - T)
        busy = self.busy_t > 0
        # target speed profile: hold still while busy, else trapezoid to the goal
        if busy:
            v_des = 0.0
        else:
            d = self.goal - self.pref
            v_des = np.sign(d) * min(self.vref, np.sqrt(2 * self.aref * abs(d)))
        a_ref = np.clip((v_des - self.wref) / T, -self.aref, self.aref)
        self.wref += a_ref * T
        self.pref += self.wref * T
        # slide the target with the robot if it is pushed too far from it
        e = phi - self.pref
        sliding = abs(e) > self.emax
        if sliding:
            self.pref = phi - np.sign(e) * self.emax
            e = phi - self.pref
        if not (busy or sliding):
            self.z = np.clip(self.z + T * e, -self.zmax, self.zmax)
        th_ref = C * a_ref / LAM**2
        a = a_ref - (K @ [e, self.wc - self.wref, th - th_ref, thd, self.z])
        self.wc = np.clip(self.wc + a * T, -U_MAX, U_MAX)
        return self.wc, self.pref


HERE = os.path.dirname(os.path.abspath(__file__))
LOG44 = os.path.join(HERE, "..", "logs", "2026-12-23_1619_accelLQR-v2_umax9_pushes.txt")
PUSH_WIN = ((0.36, 0.56), (1.58, 1.78), (2.80, 2.96))   # log time of pushes 1-3 (s)


def push_profile(path=LOG44):
    """Disturbance tilt-accel during run 4-4's pushes, zero outside the windows."""
    rows = [l.split() for l in open(path) if len(l.split()) == 10 and l.split()[0].isdigit()]
    d = np.array(rows, float)
    t = np.arange(len(d)) * T
    th, thd, phi = d[:, 1], d[:, 2], d[:, 4]
    sm = lambda x, n: np.convolve(x, np.ones(n) / n, 'same')
    w = np.gradient(sm(phi, 9), T)
    dist = sm(np.gradient(sm(thd, 5), T) - LAM**2 * th + C * np.gradient(sm(w, 9), T), 11)
    keep = np.zeros_like(t, bool)
    for a, b in PUSH_WIN:
        keep |= (t >= a) & (t < b)
    return t, np.where(keep, dist, 0.0)


def run(ctrl, tsim, pushes=(), goal=None, replay=None, phi0=0.0, b=0.019, dsub=10,
        seed=0, gn=0.01, tw=0.02):
    """pushes: list of (t_start, tilt-accel rad/s^2) applied for 0.1 s.
    replay: (t, d, t_offset, gain) disturbance samples at T, from t_offset.
    goal: (t, phi_goal) -- Moving only: set the drive target at time t.
    phi0: start the wheels at this angle (rad), at rest."""
    rng = np.random.default_rng(seed)
    dt = T / dsub
    th, thd, wm, am, aw, ww = 0.0, 0.0, 0.0, phi0, phi0, 0.0
    cnt_prev, integ = int(np.floor(phi0 / QENC)), 0.0
    buf = deque([(0.0, 0.0)] * 2, maxlen=2)
    out = []
    for k in range(int(tsim / T)):
        t = k * T
        if goal is not None and t >= goal[0]:
            ctrl.goal = goal[1]
        cnt = int(np.floor(am / QENC))
        wmeas = (cnt - cnt_prev) * QENC / T
        cnt_prev = cnt
        phi = cnt * QENC
        buf.append((th, thd))
        thm, thdm = buf[0]
        thdm += rng.normal(0, gn)
        u, pref = ctrl.step(phi, thm, thdm, t)
        err = u - wmeas
        integ = np.clip(integ + KI_V * err * T, -12, 12)
        V = KW_FF * u + KP_V * err + integ
        if abs(u) > 0.02:
            V += V_FF * np.sign(u)
        V = np.clip(V, -12, 12)
        push = sum(p for (tp, p) in pushes if tp <= t < tp + 0.1)
        if replay is not None:
            rt, rd, roff, rgain = replay
            j = int(round((t - roff) / T))
            if 0 <= j < len(rd):
                push += rgain * rd[j]
        for _ in range(dsub):
            sg = np.sign(wm) if wm != 0 else np.sign(V)
            fr = VC_TRUE * sg if (wm != 0 or abs(V) > VC_TRUE) else V
            wm += (V - fr - KW_TRUE * wm) / (KW_TRUE * TAU) * dt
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
            thd += (LAM**2 * th - C * wd + push) * dt
            th += thd * dt
        out.append((t, th, thd, u, phi, pref))
        if abs(th) > 0.6:
            break
    return np.array(out)


def report(o, name, tsim, t_after=None):
    t, th, thd, u, phi, pref = o.T
    fell = abs(th[-1]) > 0.6
    s = f"{name:28s} "
    s += f"FELL at {t[-1]:5.2f} s " if fell else "survived     "
    s += (f"| max|theta| {np.abs(th).max():.3f}  max|wc| {np.abs(u).max():.1f}  "
          f"t at |wc|=9: {np.sum(np.abs(u) >= U_MAX - 1e-6) * T:.2f} s  "
          f"max phi {phi.max():+.1f} ({phi.max() * R_WHEEL * 100:.0f} cm)")
    if not fell:
        s += f"  end phi {phi[-1]:+.2f} ({phi[-1] * R_WHEEL * 100:+.0f} cm)"
        if t_after is not None:
            m = t >= t_after
            s += f"  theta p-p after {t_after:.0f}s {np.ptp(th[m]):.3f}"
    return s


def time_to(o, target, tol, t0):
    t, phi = o[:, 0], o[:, 4]
    inside = np.abs(phi - target) < tol
    for i in range(len(t)):
        if t[i] >= t0 and inside[i:].all():
            return t[i] - t0
    return None


def main():
    # Run 4-4's three pushes, replayed at the logged times after 5 s of calm.
    t0 = 5.0
    rt, rd = push_profile()
    for (a, b) in PUSH_WIN:
        m = (rt >= a) & (rt < b)
        print(f"  push at log {a:.2f} s: peak {rd[m].max():5.1f} rad/s^2, "
              f"impulse {rd[m].sum() * T:+.2f} rad/s")
    tsim = t0 + 15.0
    t3 = t0 + PUSH_WIN[2][0]

    p3 = rd[(rt >= PUSH_WIN[2][0]) & (rt < PUSH_WIN[2][1])]     # push 3's shape
    CTRLS = (Fixed, Clamp, Moving)

    print("\n== Test A: push 3's shape from standing still, scaled until it falls ==")
    for C_ in CTRLS:
        ok = [g for g in np.arange(1.0, 2.51, 0.1)
              if abs(run(C_(), 12.0, replay=(None, p3, 2.0, g))[-1, 1]) <= 0.6]
        best = max(ok) if ok else None
        o = run(C_(), 15.0, replay=(None, p3, 2.0, 1.0))
        tt = time_to(o, 0.0, 0.3, 2.0) if abs(o[-1, 1]) <= 0.6 else None
        print(f"  {C_.name:28s} survives up to x{best:.1f} (impulse "
              f"{best * p3.sum() * T:.2f} rad/s)" if best else f"  {C_.name:28s} falls at x1.0",
              f"| x1.0: max phi {o[:, 4].max() * R_WHEEL * 100:.0f} cm,"
              f" home (±1 cm) {'%.1f s' % tt if tt else 'never'} after the push")

    print("\n== Test B: the run-back. Start at rest 26 cm forward of home (phi +7.6) ==")
    cases = [("fixed, int(phi) 0", Fixed, dict()),
             ("fixed, int(phi) +12 (as robot)", Fixed, dict(z=12.0)),
             ("clamp, int(phi) +5", Clamp, dict(z=5.0)),
             ("moving, target slid to +5.6", Moving, dict(pref=5.6))]
    for name, C_, init in cases:
        c = C_()
        for k, v in init.items():
            setattr(c, k, v)
        o = run(c, 25.0, phi0=7.6)
        t, th, thd, u, phi, pref = o.T
        tt = time_to(o, 0.0, 0.3, 0.0) if abs(th[-1]) <= 0.6 else None
        print(f"  {name:32s} " + ("FELL at %.2f s" % t[-1] if tt is None and abs(th[-1]) > 0.6 else "survived ")
              + f"| max|theta| {np.abs(th).max():.3f}  max|wc| {np.abs(u).max():.1f}"
              f"  t at |wc|=9 {np.sum(np.abs(u) >= U_MAX - 1e-6) * T:.2f} s"
              f"  undershoot {min(phi.min(), 0) * R_WHEEL * 100:+.0f} cm"
              f"  home (±1 cm) {'%.1f s' % tt if tt else '-'}")

    print("\n== Test C: run 4-4's three pushes, push 3 moved -0.6..+0.6 s (13 timings) ==")
    i3 = (rt >= PUSH_WIN[2][0]) & (rt < PUSH_WIN[2][1])
    base = np.where(i3, 0.0, rd)
    j3 = int(PUSH_WIN[2][0] / T)
    for gain in (1.0, 1.2):
        line = f"  pushes x{gain:.1f}: "
        for C_ in CTRLS:
            n = 0
            for sh in np.arange(-0.6, 0.61, 0.1):
                d = np.r_[base, np.zeros(400)].copy()
                j = j3 + int(round(sh / T))
                d[j:j + len(p3)] += p3
                n += abs(run(C_(), 20.0, replay=(None, d, 5.0, gain))[-1, 1]) <= 0.6
            line += f"{C_.name.split(' ')[0]} {n}/13   "
        print(line)

    print("\n== Test 2: drive 25 cm (phi goal +7.2 rad) and stop, moving target only ==")
    for vref, aref in ((1.5, 1.5), (3.0, 2.0), (5.0, 3.0)):
        c = Moving(vref=vref, aref=aref)
        o = run(c, 20.0, goal=(2.0, 7.2))
        t, th, thd, u, phi, pref = o.T
        tt = time_to(o, 7.2, 0.3, 2.0)
        over = phi.max() - 7.2
        print(f"  V_REF {vref:.1f} rad/s ({vref * R_WHEEL * 100:.0f} cm/s), A_REF {aref:.1f}: "
              + report(o, "", 20.0).split('|', 1)[1].split('  max phi')[0]
              + f"  overshoot {over * R_WHEEL * 100:+.1f} cm"
              + f"  settled (±1 cm) {'%.1f s' % tt if tt is not None else 'no'} after the command"
              + f"  max |phi - target| {np.abs(phi - pref).max():.2f} rad")

    print("\n  For contrast: the fixed controller given the same 25 cm as a step"
          " (what 'driving' would be without a moving target):")
    f = Fixed()

    class Step(Fixed):
        def step(s, phi, th, thd, t):
            return Fixed.step(s, phi - (7.2 if t >= 2.0 else 0.0), th, thd, t)
    o = run(Step(), 20.0)
    print("   ", report(o, "fixed, 25 cm step", 20.0))

    print("\n== Normal balancing, no disturbance (does the moving target change the sway?) ==")
    for C_ in (Fixed, Moving):
        o = run(C_(), 40.0)
        m = o[:, 0] >= 20
        print(f"  {C_.name:28s} theta p-p {np.ptp(o[m, 1]):.4f}  phi p-p {np.ptp(o[m, 4]):.3f}"
              f"  wc range ({o[m, 3].min():+.2f},{o[m, 3].max():+.2f})")


if __name__ == "__main__":
    main()

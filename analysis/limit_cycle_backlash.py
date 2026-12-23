#!/usr/bin/env python3
"""Limit-cycle analysis of the accel-input LQR v2 (2026-12-23).

Question: what causes the ~0.65 s sway in the 250 s balance run
(logs/2026-12-22_1655_accelLQR-v2_ring_250s.txt)?

Run:  python3 analysis/limit_cycle_backlash.py      (numpy only)

What it does
  1. Fits the actuator (commanded wc -> encoder phi) from the trace.
  2. Harmonic fit at the cycle frequency: measured tilt-per-wheel-speed vs the
     design model  theta/omega = -c*s/(s^2 - lambda^2).
  3. Nonlinear 200 Hz simulation of the firmware loop (encoder quantisation,
     inner PI loop, 2.9 V friction feed-forward, Coulomb friction, optional
     gearbox backlash between the motor-side encoder and the wheel), and the
     same signature computed on the simulated cycle.
  4. Tries the candidate fixes on the backlash model.

Findings (2026-12-23, model only -- not yet confirmed on hardware)
  * The firmware law matches the trace (residual 0.5 vs 14.6 rad/s^2 rms).
  * The actuator is fast: tau ~10 ms + 1 sample. Friction/stiction, delay and
    quantisation alone give u ~ +/-0.2 rad/s in simulation, not the robot's
    -2.7..+1.7.
  * At the cycle frequency the plant gain is 0.58x the model with ~26 deg of
    extra phase lag. Backlash of half-width 0.03-0.08 rad at the wheel
    reproduces that (0.57-0.58x, -21..-25 deg) and a 0.7-0.85 s cycle;
    without backlash neither matches.
  * On the backlash model, fading or lowering V_FRICTION makes the cycle
    LARGER (the kick crosses the dead zone faster), and gentler LQR weights
    barely change it.

Update (2026-12-23, hardware): backlash inversion with b_c = 0.015 doubled the
sway (run 4-9; see backlash_comp_sim.py). The dead zone at a reversal is below
~0.01 rad, so backlash is probably NOT the main cause; the matching gain and
phase here may come from another lag (tyre/shaft compliance, the accelerometer
in the tilt estimate). Note this script still uses the old fake-volt motor
constants (K_w 1.38, 2.9 V).
"""
import numpy as np
from collections import deque
import os

HERE = os.path.dirname(os.path.abspath(__file__))
LOG = os.path.join(HERE, "..", "logs", "2026-12-22_1655_accelLQR-v2_ring_250s.txt")
T = 0.005
QENC = 2 * np.pi / 1974
K_V2 = np.array([-2.724801, -3.212271, -674.112661, -103.600294, -1.0])


def load(path=LOG, n=590):
    """First n rows: 245.36-248.30 s, undisturbed (the push is at 248.36 s)."""
    rows = [l.split() for l in open(path, errors="ignore") if l[:1].isdigit()]
    return np.array(rows, float)[:n]


def lqr(lam=6.5, c=0.18, Q=(1, 1, 1e3, 1, 1), R=1.0):
    """Continuous LQR on the design model via the Hamiltonian (no scipy)."""
    A = np.array([[0, 1, 0, 0, 0], [0, 0, 0, 0, 0], [0, 0, 0, 1, 0],
                  [0, 0, lam**2, 0, 0], [1, 0, 0, 0, 0]], float)
    B = np.array([[0], [1], [0], [-c], [0]], float)
    H = np.block([[A, -B @ B.T / R], [-np.diag(Q), -A.T]])
    ev, V = np.linalg.eig(H)
    Vs = V[:, ev.real < 0]
    P = np.real(Vs[5:] @ np.linalg.inv(Vs[:5]))
    return (B.T @ P / R).ravel()


def harmonic(th, u, phi, lam=6.5, c=0.18):
    """Frequency of the cycle, and measured theta/omega relative to the model."""
    t = np.arange(len(th)) * T
    fs = np.linspace(0.5, 3, 500)
    f0 = fs[np.argmax([abs(np.sum((u - u.mean()) * np.exp(-2j * np.pi * f * t))) for f in fs])]
    w0 = 2 * np.pi * f0
    X = np.c_[np.cos(w0 * t), np.sin(w0 * t), np.ones_like(t), t]
    H = lambda x: (lambda k: k[0] - 1j * k[1])(np.linalg.lstsq(X, x, rcond=None)[0])
    G = H(th) / (H(phi) * 1j * w0)
    s = 1j * w0
    Gm = -c * s / (s * s - lam**2)
    return f0, abs(G) / abs(Gm), np.degrees(np.angle(G) - np.angle(Gm))


def sim(K=K_V2, lam=6.5, c=0.18, tau=0.01, sdelay=1, b=0.0, Vff=2.9, Vc=2.9,
        fade=0.0, tsim=30, dsub=10, seed=0, gn=0.01, tw=0.02):
    """Firmware loop at 200 Hz on a nonlinear plant.
    b    : gearbox backlash half-width at the wheel (rad); encoder is motor-side.
    Vc   : true Coulomb friction (V); Vff the firmware's feed-forward kick.
    fade : 0 = sign() kick as now; >0 = kick ramps in over |u| < fade rad/s."""
    rng = np.random.default_rng(seed)
    Kw = 1.38
    dt = T / dsub
    th, thd, wm, am, aw, ww = 0.01, 0.0, 0.0, 0.0, 0.0, 0.0
    cnt_prev, wc, z, integ = 0, 0.0, 0.0, 0.0
    buf = deque([(0.01, 0.0)] * (sdelay + 1), maxlen=sdelay + 1)
    out = []
    for _ in range(int(tsim / T)):
        cnt = int(np.floor(am / QENC))
        wmeas = (cnt - cnt_prev) * QENC / T
        cnt_prev = cnt
        phi = cnt * QENC
        buf.append((th, thd))
        thm, thdm = buf[0]
        thdm += rng.normal(0, gn)
        z = np.clip(z + T * phi, -20, 20)
        a = -(K @ [phi, wc, thm, thdm, z])
        wc = np.clip(wc + a * T, -6, 6)
        u = wc
        err = u - wmeas
        integ = np.clip(integ + 15 * err * T, -12, 12)
        V = 1.38 * u + 1.5 * err + integ
        if fade > 0:
            V += Vff * np.clip(u / fade, -1, 1)
        elif abs(u) > 0.02:
            V += Vff * np.sign(u)
        V = np.clip(V, -12, 12)
        for _ in range(dsub):
            sg = np.sign(wm) if wm != 0 else np.sign(V)
            fr = Vc * sg if (wm != 0 or abs(V) > Vc) else V
            wm += (V - fr - Kw * wm) / (Kw * tau) * dt
            am += wm * dt
            gap = am - aw
            if abs(gap) < b:                 # in the dead zone: wheel coasts
                wwn = ww - ww * dt / tw
                aw += wwn * dt
            else:                            # engaged: wheel follows the motor
                wwn = wm
                aw = am - np.sign(gap) * b
            wd = (wwn - ww) / dt
            ww = wwn
            thd += (lam**2 * th - c * wd) * dt
            th += thd * dt
        out.append((th, u, phi, wmeas))
        if abs(th) > 0.6:
            break
    return np.array(out)


def summary(o, name):
    if abs(o[-1, 0]) > 0.6:
        return f"{name:28s} FELL at {len(o) * T:.2f} s"
    s = o[-int(10 / T):]
    th, u, phi = s[:, 0], s[:, 1], s[:, 2]
    f0, g, p = harmonic(th, u, phi)
    return (f"{name:28s} th p-p={np.ptp(th):.4f}  phi p-p={np.ptp(phi):.3f}  "
            f"u=({u.min():+.2f},{u.max():+.2f})  period={1 / f0:.2f}s  "
            f"gain={g:.2f}  phase={p:+.0f}deg")


def main():
    d = load()
    th, thd, u, phi = d[:, 1], d[:, 2], d[:, 3], d[:, 4]

    # 1. Actuator fit: wheel speed = first-order lag + delay of the command
    best = None
    for tau in np.arange(0.005, 0.12, 0.005):
        al = np.exp(-T / tau)
        for dl in range(8):
            w = np.zeros_like(u)
            for k in range(1, len(u)):
                w[k] = al * w[k - 1] + (1 - al) * u[max(k - 1 - dl, 0)]
            e = phi - np.cumsum(w) * T
            r = np.std(e)
            if best is None or r < best[0]:
                best = (r, tau, dl)
    print(f"actuator fit: tau={best[1]:.3f} s, delay={best[2]} samples (rms {best[0]:.4f} rad)")

    # 2. Plant signature on the robot (u shifted one row: row k logs u before that tick)
    f0, g, p = harmonic(th, np.r_[u[1:], u[-1]], phi)
    print(f"ROBOT: period={1 / f0:.2f}s  gain={g:.2f}x model  phase={p:+.0f}deg  "
          f"th p-p={np.ptp(th):.4f}  phi p-p={np.ptp(phi):.3f}  u=({u.min():+.2f},{u.max():+.2f})\n")

    # 3. Which nonlinearity reproduces it?
    print(summary(sim(Vff=0, Vc=0, gn=0.02), "no friction, no backlash"))
    print(summary(sim(), "friction 2.9 V (FF 2.9 V)"))
    print(summary(sim(Vc=1.5), "true friction 1.5 V"))
    for b in (0.03, 0.06, 0.08):
        print(summary(sim(b=b), f"backlash b={b}"))

    # 4. Candidate fixes, on the backlash model
    print("\nfixes on backlash b=0.06:")
    for fade in (0.3, 1.0):
        print(summary(sim(b=0.06, fade=fade), f"  V_FRICTION fade {fade}"))
    print(summary(sim(b=0.06, Vff=1.0), "  V_FRICTION 1.0"))
    for R in (3, 10):
        print(summary(sim(K=lqr(R=R), b=0.06), f"  LQR R={R}"))


if __name__ == "__main__":
    main()

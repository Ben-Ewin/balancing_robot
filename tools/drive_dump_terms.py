"""drive_dump_terms.py -- split a balance-log dump into the controller's terms.

    python3 tools/drive_dump_terms.py logs/<capture>.txt [leanff_deg] [block]

Reads the LAST LOG_BEGIN..LOG_END dump that has the pref,wref,z columns
(2026-12-25 builds) and prints, per block of samples (default 40 = 0.2 s), the
mean lean, accelerometer angle, wheel speed and each term's contribution to the
acceleration demand a = a_ref - K(x - x_ref), in rad/s^2. A block whose terms sum
to ~0 while the robot is not moving means the controller is asking for a lean it
is getting -- something outside is resisting (see README section 8.9 item 3).
Gains as in controller.c (KA_*); th_ref includes the lean feed-forward.
"""
import statistics as st
import sys

KP, KW, KT, KD, KZ = -2.724801, -3.212271, -674.112661, -103.600294, -1.0
FF = (float(sys.argv[2]) if len(sys.argv) > 2 else 0.0) / 57.29578
BLK = int(sys.argv[3]) if len(sys.argv) > 3 else 40

dumps, rows = [], None
for line in open(sys.argv[1], errors='ignore'):
    if line.startswith('LOG_BEGIN'):
        rows = []
        continue
    if line.startswith('LOG_END'):
        if rows:
            dumps.append(rows)
        rows = None
        continue
    if rows is not None:
        p = line.split()
        if len(p) == 16:
            try:
                rows.append([float(x) for x in p])
            except ValueError:
                pass
if rows:
    dumps.append(rows)                 # dump cut short: use what arrived
rows = dumps[-1]


def thff(x):
    return FF * max(-1.0, min(1.0, x[14] / 0.5))


print("cols: i th thd ucmd phi wA wB acc gyro thkf psi psienc bl pref wref z")
for k in range(0, len(rows), BLK):
    w = rows[k:k + BLK]

    def m(f):
        return st.mean(f(x) for x in w)
    ph = m(lambda x: -KP * (x[4] - x[13]))
    pw = m(lambda x: -KW * (x[3] - x[14]))
    pt = m(lambda x: -KT * (x[1] - thff(x)))
    pd = m(lambda x: -KD * x[2])
    pz = m(lambda x: -KZ * x[15])
    print(f"t={w[0][0] / 200:7.2f} th={m(lambda x: x[1]) * 57.3:5.2f}d acc={m(lambda x: x[7]) * 57.3:5.2f}d "
          f"phi:{ph:6.2f} w:{pw:6.2f} th:{pt:7.2f} thd:{pd:6.2f} z:{pz:6.2f} sum:{ph + pw + pt + pd + pz:6.2f} "
          f"wheel={m(lambda x: (x[5] + x[6]) / 2):5.2f} wref={w[0][14]:5.2f} e={w[0][4] - w[0][13]:5.2f} phi={w[0][4]:5.2f}")

# Trace logs

These are raw serial captures of the robot's RAM log, kept as evidence for the current
design and as baselines for future tuning. Each file is exactly what came over
`/dev/ttyACM0`. Ignore any boot text or stray bytes; parse each `LOG_BEGIN … LOG_END`
block:

```
LOG_BEGIN rate=<Hz> n=<rows> [total=…] [balanced_s=…] diag=<mode> cols=<columns> [gbias=<rad/s>]
<one row per sample, space-separated, in the order given by cols>
LOG_END
```

Time is `i / rate` seconds. Units: angles in rad, rates and wheel speeds in rad/s. The
columns are:

| Column | Meaning |
|---|---|
| `theta` | tilt as used by the controller (the column meaning changed with the firmware, see below) |
| `ucmd` | commanded wheel speed |
| `phi` | wheel angle relative to the chassis |
| `wmeasA`, `wmeasB` | measured wheel speeds. `wmeasB` is mirror-signed |
| `acc` | raw accelerometer tilt |
| `gyro` | raw gyro rate |
| `theta_kf` / `thetadot_kf` | the old Kalman filter's output, logged for comparison |

The firmware that made a file is described in [`../BRINGUP_TIMELINE.md`](../BRINGUP_TIMELINE.md),
session 3. Most of these builds no longer exist, so the failure runs cannot be re-recorded.

The phone videos that go with these runs are kept outside git. The filename gives the
date and time of the capture. The matching video is named `YYYYMMDD_HHMMSS…`, starting
within a minute or two of that time.

| File | Timeline | Firmware / test | What it shows | Use it for |
|---|---|---|---|---|
| `2026-12-22_1537_velLQR-M21_held-then-fell.txt` | §3.1 | velocity-input LQR with the M21·ω term, `U_MAX` 50; θ from the KF | about 1.9 s held, with the wheels flat out (slipping), then a fall | why the velocity-input law was dropped |
| `2026-12-22_1546_velLQR-armgate_runaway.txt` | §3.2 | plus the arming gate, `U_MAX` 6 | u runs from 0.9 to 6 within 15 ms at θ ≈ 0: positive wheel-speed feedback runs away | same |
| `2026-12-22_1613_stationary_glued-IMU_x2.txt` | §3.3 | `DIAG_TEST 1`, 100 Hz, motors off, old offset −0.206 | two 10 s dumps with the chassis vertical. Mean θ is +0.0285 and +0.0269 | IMU noise and gyro bias; the offset calibration |
| `2026-12-22_1618_stationary_glued-IMU.txt` | §3.3 | `DIAG_TEST 1`, repeated after the robot was re-placed | mean θ +0.0272, which shows the calibration repeats. This set `IMU_THETA_OFFSET = −0.1791` | same |
| `2026-12-22_1621_reaction_freefall.txt` | §3.4 | `DIAG_TEST 2`; θ̇ from the KF | free fall with the wheels locked gives **λ ≈ 5.7–7.3 /s**. It also shows the KF bias and ×2 errors. The grip moved at the buzz, so c is not valid here | the tipping rate λ; old estimator problems |
| `2026-12-22_1635_reaction_frozen-bias.txt` | §3.4 | `DIAG_TEST 2`; θ̇ = gyro − frozen bias | the KF tilt lags up to 0.4 rad while falling (compare the `acc`/`gyro` columns). A fingertip stayed on, so c is not valid here | why the complementary filter replaced the KF; offline estimator replay |
| `2026-12-22_1641_accelLQR-v1_oscillation.txt` | §3.5 | acceleration-input LQR, v1 gains; complementary filter | a growing ~1 s oscillation, then a fall. Hands off from about 6.1 to 7.0 s in the video. This stretch gives **c ≈ 0.18** | the coupling c that the v2 gains are designed on |
| `2026-12-22_1652_accelLQR-v2_4.7s.txt` | §3.5 | v2 gains (current), linear log | the first balance: 4.7 s hands-off, until the full log cut the motors | v2 behaviour just after release |
| `2026-12-22_1655_accelLQR-v2_ring_250s.txt` | §3.6 | v2 gains, ring log (**current firmware**) | `balanced_s=250.36`. The last 5 s show the ~0.65 s limit cycle (θ −0.007…+0.026, φ ±0.2 rad), a rejected push at about 248.4 s, and the final tip-over | **baseline for limit-cycle tuning** |

In the 1537 and 1546 files, `theta`/`thetadot` are KF outputs. From 1641 on, `theta` is
the complementary filter and `thetadot` is gyro − bias. In the `DIAG_TEST` files the motor
is driven open-loop by the test, not by the controller.

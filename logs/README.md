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
| `wmeasA`, `wmeasB` | measured wheel speeds. `wmeasB` is mirror-signed in every log up to 2026-12-22; firmware from 2026-12-23 on logs it sign-corrected |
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
| `2026-12-23_1411_accelLQR-v2_battfix_71s.txt` | §4.1 | v2 gains, battery-sense fix, volt constants ×0.584, wmeasB sign-corrected, int16 log, `batt=` in header | `balanced_s=71.38`. The limit cycle is unchanged (θ p-p 0.033, period 0.65 s). Tipped over by hand: the θ̇ steps at 70.49 s and 70.89 s are the push. Mean θ +0.024 rad. The start of the file is the tail of an earlier dump (rows 1–25, no header) | jolt-then-saturation falls; the post-battery-fix baseline |
| `2026-12-23_1433_motorchar_realvolts.txt` | §4.1 | `MOTOR_CHAR_TEST 1`, real volts, wheels off the ground; live `n: V: phi: ospeed:` lines, not a LOG block | 1 s at each of 1,2,3,4,6,8,10,12,10,…,1 V. Steady speed from the φ slope gives **V = 0.848·ω + 1.87**, no hysteresis, 12.0 rad/s at 12 V | `K_w`, `V_FRICTION`, top speed |
| `2026-12-23_1439_accelLQR-v2_measKw_62s.txt` | §4.1 | v2 gains, measured `K_w` 0.848 / `V_FRICTION` 1.87 | `balanced_s=62.02`, tipped by hand at the end. θ p-p 0.027, period 0.69 s. **Mean θ +0.049 rad; the ∫φ integrator is at its clamp, with φ ≈ −4.75 rad** (balance-point drift) | effect of the measured motor constants; the lean drift |
| `2026-12-23_1602_accelLQR-v2_imuTrim_207s.txt` | §4.1 | as 1439, plus `IMU_THETA_OFFSET` −0.1791 → −0.1301 (balance point moved after the battery reseat) | `balanced_s=206.62`, tipped by hand at the end. θ p-p 0.028, period 0.67 s. **Mean θ +0.006 rad; φ stays within ±0.3 rad of the start; implied ∫φ ≈ −3, well inside the ±20 clamp** | the IMU trim fixed the drift; the sway is unchanged |
| `2026-12-23_1619_accelLQR-v2_umax9_pushes.txt` | §4.1 | as 1602, plus `U_MAX` 6 → 9; IMU init moved into the observer thread (timeouts work, retries) | `balanced_s=10.12`; 3 forward pushes, peak θ̇ 0.68 / 1.06 / 1.28 rad/s, all recovered. After push 3 the wheels hit +9 and it rolled ~~28 cm (φ +8.2); the φ and ∫φ terms then drove it back, saturating at −9 rad/s for 0.6 s while leaning back, and it **fell backwards on the return**, not from the push | push recovery up to ~1.3 rad/s (model said ~1.2); the position loop can demand more speed than U_MAX |
| `2026-12-23_1646_accelLQR-v2_movingTarget_103s.txt` | §4.1 | as 1619, plus the moving-target position loop (`MT_*` in `controller.c`) | `balanced_s=102.61`; one push (outside the 5 s log), the operator saw it return to its starting spot; tipped by hand at the end. Calm part: θ p-p small, **mean θ −0.030 rad, so ∫φ is at about its +20 clamp**. Wheel B ran ~8% faster than A for the same command (B is open-loop) and the robot turned | first moving-target run; balance-point shift; A/B mismatch |
| `2026-12-23_1701_velstep_perwheel_heading.txt` | §4.1 | `VEL_STEP_TEST`, wheels off the ground: per-wheel PI loops + heading hold (`HEAD_KP` 2, `HEAD_DMAX` 1) | steps 0/1/3/5/8/−3 rad/s: B/A 1.00–1.01 above 1 rad/s (was 1.08–1.11 with B open-loop); A−B wheel-angle difference within 0.022 rad (~1.5 mm at the tyre) | heading-hold sign and per-wheel tracking |
| `2026-12-23_1707_accelLQR-v2_perwheel_heading_45s.txt` | §4.1 | as 1646, plus per-wheel PI loops and heading hold | `balanced_s=44.57`, tipped by hand. No visible turning. One push in the log (θ̇ 0.89 rad/s, rolled ~19 cm, heading back home). A−B wheel-angle difference within ±0.016 rad through the whole log, push included. Calm: mean θ +0.006 (∫φ off its clamp again), θ p-p 0.025 | heading hold on the floor |
| `2026-12-23_1712_accelLQR-v2_zmax40_27s.txt` | §4.1 | as 1707, plus `Z_MAX` 20 → 40 | `balanced_s=26.61`. Off-centre push (θ̇ 1.09 rad/s): rolled ~18 cm, recovered, drove home at ≤2.7 rad/s; A−B within ±0.04 rad. The operator's forced twist is before the 5 s window. Ends with a backward tip at 4.25 s | Z_MAX 40; heading hold under an off-centre push |
| `2026-12-23_1723_gyroaxis_handturn.txt` | §4.1 | `GYRO_AXIS_TEST`, motors off: gyro and accel means every 0.1 s, gyro integrals (bias from the first 2 s) | still: bias X −0.0139, Y −0.0075, Z +0.021 rad/s, drift < 0.001 rad in 14 s. Hand turns upright: gyro X +1.57 (left 90°), −1.66 (right ~95°); Y only on tilting. Accel Z reads −11.1 / +8.4 on opposite faces (≈ −1.35 m/s² offset ≈ the −0.13 rad `IMU_THETA_OFFSET`) | yaw = gyro X, left positive (some lines garbled by serial drops) |
| `2026-12-23_2330_gyroaxis_roll_encyaw.txt` | §4.1 | `GYRO_AXIS_TEST` + `enc:` column (encoder yaw r·(A−B)/W, r 34.25 mm, W 230 mm), motors off; rolled by hand on the floor, ~90° left/right twice (t ≈ 53–76 s) | gyro Δψ +1.69, −1.66, −1.60, +1.74 rad; encoder Δψ +1.54, −1.50, −1.44, +1.53 (ratio 0.88–0.91). Bias still warming: gyro X −0.019 → −0.013 rad/s over the first few minutes (previous capture) | `HEAD_GYRO_SIGN` = +1 confirmed; encoders read ~10% less yaw than the gyro (effective track ~207 mm, or scrub) |
| `2026-12-23_2340_accelLQR-v2_gyroheading_twist_16s.txt` | §4.1 | as 1712, plus gyro heading hold (`HEAD_GYRO_*`, K 1 /s); log adds `psi`, `psienc` | `balanced_s=16.01`, tipped by hand. ψ +0.002 at 11 s (no drift). Twisted right by hand: ψ −0.60 rad (34°) while the encoder yaw moved only +0.08 (tyres slid). After release, ψ back to −0.03 at 2 s and −0.01 at 2.8 s; the wheels made the turn (encoder yaw +0.08 → +0.56) | gyro heading undoes a slipped twist |
| `2026-12-23_2355_accelLQR-v2_backlash015_41s.txt` | §4.1 | as 2340, plus backlash inversion `BL_B` 0.015, `BL_RATE` 3; log adds `blpaid` | `balanced_s=40.76`, tipped by hand, no pushes. θ p-p 0.057, θ̇ std 0.23, wc reversals 6.5/s (no comp: 0.025–0.028, 0.10, 2.5–2.8/s). θ̇ jumps 0.3–0.6 rad/s at each kick. Mean θ −0.025 (battery?) | backlash inversion makes the sway worse; turned off |
| `2026-12-24_0010_accelLQR-v2_cftau3_35s.txt` | §4.1 | as 2355 with `BL_B` 0, plus `CF_TAU` 1 → 3 s | `balanced_s=34.67`, tipped by hand, no pushes. θ p-p 0.036–0.039, gyro θ̇ std 0.14, period 0.64 s, wc reversals 3.1/s (τ 1 runs 4-3/4-6: 0.025–0.028, 0.10, 0.67 s, 2.5–2.8/s). Mean θ −0.043 (battery shifted?) | the accelerometer leak does not drive the sway; `CF_TAU` back to 1 |
| `2026-12-24_0057_drivetest1_serial.txt` | §8.2 | drive layer (`drive.c`), floor test over the ST-Link serial link: `drive 0.05 0` 4 s, hold 4 s, `drive 0 0.5` 3 s, hold 3 s, `drive -0.05 0` 4 s, hold 4 s, one command, then the watchdog; `status` polled at 10 Hz | spin about the centre, ψ 1.53 rad; gyro and encoder yaw agree (psienc 1.52). Straight phases moved ~2 cm and 0 (operator: "didn't move the 15 cm"). The watchdog stopped it | the controller's φ was wheel A only, so the spin read as travel; φ is now the mean of the wheels |
| `2026-12-24_0115_drivetest2_serial.txt` | §8.2 | as 0057, plus φ = mean of the wheels and `status` extended with phi, pref, wref, z, busy, wc | before driving the robot sat 2 rad ahead of its target (sliding), with z frozen at 0.70. Forward: φ 6.98 → 12.04 (~17 cm, seen on video). Spin: φ steady, ψ 1.52. Back: target −3 rad, robot −0.8 rad. z rose 0.7 → 20 over the test. `balanced_s=103.41`, tipped by hand; dump mean θ −0.010 | forward works, back does not; z frozen while sliding |
| `2026-12-24_0114_drivetest3_zslide_serial.txt` | §8.2 | as 0115, plus z integrates while the target is sliding | z was 26 before driving and swung 7–34 during the test; the robot stayed within ±5 cm, 2 rad from its target, through both straight phases. Spin fine (ψ 1.52). `balanced_s=147.42`, tipped by hand; dump: filtered θ −0.015 against accelerometer tilt −0.010 to −0.020 | balance point off ~2° and moving; the drive command is worth < 1° of tilt; secure the battery next |
| `2026-12-24_2202_stand120s_drivetest4_serial.txt` | §8.2 | as 0114, battery secured, U2 replaced; 120 s standing (status at 2 Hz), then the same drive script | standing: within ±1.3 cm, \|e\| ≤ 0.4 rad, z 0–10.5 (slow ~100 s swing). Forward: target +2.4 rad, robot +0.4 (pinned 2 rad behind). Spin: ψ 1.52 and φ 1.2 → 4.7 (caught up). Back: target −4.4, robot −4.5 rad (15 cm). `balanced_s=304.69`, tipped by hand; dump mean θ −0.0016, θ̇ 0 | balance point fixed; backward drives, forward lags until the wheels are moving |

In the 1537 and 1546 files, `theta`/`thetadot` are KF outputs. From 1641 on, `theta` is
the complementary filter and `thetadot` is gyro − bias. In the `DIAG_TEST` files the motor
is driven open-loop by the test, not by the controller.

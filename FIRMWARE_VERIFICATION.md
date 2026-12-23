# Balancing Robot — Firmware vs. MATLAB-Design Verification

Ground-up audit of the STM32 firmware against the MATLAB design
(`matlab/`), plus direct hardware measurements. Goal: confirm every constant
and that the estimator + controller are implemented correctly **before** tuning.

Legend: ✅ matches design / verified · ⚠️ deviation or suspect · ❌ bug.

---

## 1. Physical / model constants (source: `matlab/run_balancingRobot_sim.m`)

| Symbol | Value | Meaning | In firmware | Status |
|---|---|---|---|---|
| `mc` | 1.0076 kg | chassis mass | baked into A,B,K,KF | ✅ |
| `Jc` | 0.021733 kg·m² | chassis inertia | baked in | ✅ |
| `mw` | 0.078 kg | wheel mass | baked in | ✅ |
| `Jw` | 0 | wheel inertia (neglected) | baked in | ✅ |
| `l`  | 0.1089 m | CoM height above axle | baked in | ✅ |
| `r`  | 0.0685 m | wheel radius | baked in | ❌ 2026-12-23: 68.5 mm is the wheel **diameter**; r = 0.03425 m (fixed in `matlab/`; the gains on the robot use measured λ, c) |
| `g`  | 9.8 m/s² | gravity | baked in | ✅ |
| `b_phi`, `b_theta` | 0.3, 0.1 (nonlinear sim) / **0, 0** (linearization) | damping | linearization used 0,0 | ✅ |
| `alpha` | 0 for linearization (5° for the sim plant) | mounting tilt offset | n/a (offset handled by IMU zero) | ✅ |

Velocity-input model (state `[phi, theta, p_theta]`, input `omega` = wheel
velocity), linearized about upright — matches firmware observer/controller
state layout. ✅

## 2. LQR controller (source: `matlab/classDiscreteLQRcontrol.m`)

- Cost `Q = diag([1, 1e4, 1, 1])` (last = integrator), `R = 1`. ✅
- Gain computed with **continuous** `lqr(A_int, B_int, Q, R)` →
  **gains are sample-rate-independent.**
- `K = [-2.59080032, -124.13947918, -305.79276152, -1.0]`
  = `[k_phi, k_theta, k_ptheta, k_z]`. Firmware `controller.c` matches. ✅
- `p_theta = D0·theta_dot`, `D0 = 0.0538089` → effective `k_thetadot =
  k_ptheta·D0 = -16.4544`. ✅
- Firmware regulates to 0 (drops the sim's reference feed-forward `N_x`,`N_u`,
  which only matter for driving `phi` to a non-zero set-point). ✅ for balancing.

## 3. Kalman filter (source: `matlab/KalmanFilter.m`, `runSSKF`)

- States `[omega; theta; bias]`, `C = [[0 1 0],[1 0 1]]` (accel→angle,
  gyro→velocity+bias). ✅
- Steady-state gain `Kb` matches firmware `observer.c` exactly. ✅
- `Ak = (I − Kb·C)·(I + T·Ac)` reproduces firmware `Ak` to 6 d.p. **with
  `T = 0.005 s`.** ✅ (arithmetic verified)
- Velocity read-out needs `×2` (`GYRO_SCALING_FACTOR = 2.0`), matching MATLAB
  `x_KF(:,1)*2.0`. ✅

## 4. IMU scaling (source: `IMU.c`, MPU6050 ±4g / ±250°/s)

| Quantity | Firmware | Check | Status |
|---|---|---|---|
| Accel | `raw / 835.04` → m/s² | 8192 LSB/g ÷ 9.81 ≈ 835 | ✅ |
| Gyro  | `raw / 7509.6` → rad/s | 131 LSB/(°/s) × 180/π ≈ 7507 | ✅ |
| Angle | `atan2(accZ, accX) − (−0.206)` | d/dt matches +gyroY (fusion-consistent) | ✅ |

Gyro is in **rad/s**, matching the KF training-data units. ✅

## 5. Motor (source: `matlab/motorSysID_electrical.m` + **direct measurement**)

Model `V = Ra·I + Kw·omega`.

| Param | sysID fit | Direct measurement | Status |
|---|---|---|---|
| `Ra` | 5.1537 Ω | — | (electrical) |
| `Kw` | **5.0575 V·s/rad** | **≈ 1.38 V·s/rad** | ❌ see below |
| friction deadband | — | **≈ 2.9 V** | ❌ not modelled |
| max wheel speed | — | **≈ 6.6 rad/s (0.45 m/s) @ 12 V** | — |
| response | — | ~60 ms to speed | — |

Direct open-loop test (apply known V, measure wheel speed from encoder `phi`):
4 V→0.82, 8 V→3.7, 12 V→6.6 rad/s ⇒ `V ≈ 1.38·omega + 2.9`. The sysID `Kw =
5.057` is physically impossible (12 V with Ke=5.057 ⇒ negative current); its
fit "velocity" was evidently miscalibrated (likely the `observer_speed` bug
below), so firmware **over-drives the wheels ~3.7×**.

## 6. Encoder / PWM / clock

| Item | Value | Status |
|---|---|---|
| SYSCLK / APB1 timer clk | 100 MHz / 100 MHz | ✅ |
| PWM (TIM3, psc 38, per 255) | 10.0 kHz locked-antiphase | ✅ (works; char test clean) |
| `REV_COUNT` | 1974 counts/wheel-rev (4× quadrature, PC0–3) | ✅ assumed; confirm includes gearbox |
| Motor driver | L298 dual H-bridge | ✅ functioning at 10 kHz |

---

## FINDINGS / BOTTLENECKS (most to least severe)

1. ❌ **Loop runs at 50 Hz; whole design is 200 Hz.** KF (`T=0.005`) and the
   LQR ZOH (`T=1/200`) were both designed for **200 Hz**, firmware timer is
   **20 ms**. The KF angle pole (0.823) that should settle in ~26 ms instead
   takes ~100 ms in real time — a huge estimator lag inside the loop of an
   unstable ~100 ms pendulum. **Most likely dominant cause of not balancing.**
   Fix: observer timer 20 ms → **5 ms**, `CTRL_T` 0.02 → **0.005**.

2. ❌ **`K_w = 5.057` over-drives ~3.7×** (should be ≈1.38, the measured Ke).
   The velocity feed-forward applies ~3.7× too much voltage, so actual wheel
   speed ≈ 3.7× the LQR's commanded `omega` — effective loop gain 3.7× hotter
   than designed. Fix: set `K_w ≈ 1.38`.

3. ❌ **Friction deadband ~2.9 V not compensated.** Near upright the command is
   small; below ~2.9 V the wheels don't move at all → dead zone with no fine
   control. Fix: add Coulomb feed-forward `+ sign(omega)·V_friction`.

4. ❌ **`observer_speed` reads 5× low** — `update_speed()` divides by
   `OBSERVER_PERIOD = 100 ms` but is called every 20 ms (and will be every
   5 ms at 200 Hz → 20× low). Not used by the controller, but it corrupted the
   motor sysID (finding 2). Fix: divide by the real loop period.

5. ⚠️ **Telemetry garbles under motor drive** (rapid locked-antiphase
   reversals glitch the UART). At 200 Hz a blocking `printf` also overruns the
   5 ms loop. Fix for tuning: **log to a RAM buffer, dump after** the run.

6. ✅ Motor driver / PWM / IMU bus were earlier bugs, now fixed and verified
   (char test clean, IMU `whoami=0x68`, `i2cerr=0`).

## Recommended order of fixes (before tuning)

1. Move the loop to **200 Hz** (match the design) — biggest expected win.
2. Recalibrate the actuator to physical truth: **`K_w ≈ 1.38` + ~2.9 V
   friction feed-forward** so commanded `omega` ≈ actual wheel velocity (what
   the velocity-input LQR assumes).
3. Fix `observer_speed` scaling (correctness).
4. Add **RAM logging** for clean, high-rate tuning traces.
5. *Then* tune (video + logged files), starting from the as-designed gains.

> All five items above were done on 2026-12-20/21 (see [BRINGUP_TIMELINE.md](BRINGUP_TIMELINE.md)).

## Addendum (2026-12-22): further findings on hardware

These came after the audit above. They are why the as-designed controller never balanced,
and they led to the controller that does (README §8.2).

| # | Finding | How it was found | Resolution |
|---|---|---|---|
| 7 | ❌ p_θ was formed as `D0·θ̇` only. The design is p_θ = M22·θ̇ + **M21·ω**. The firmware also folded K_pθ·M22 into θ̇ and dropped the K_pθ·M21·ω ≈ −3.86·ω term | Code vs `Linearise_velocity_system.m` | Added `M21` and `ctrl_set_omega()`. Then replaced by the acceleration-input law, because that term is **positive** feedback on measured speed and ran away on the hardware |
| 8 | ❌ **Jc double count.** `SysID_chassis.m` fits θ̈ = −(mgL·sinθ + cθ̇)/Jc, so Jc is about the pivot. M22 adds mc·l² again (0.0538 vs 0.0419) | Reading the fit model | Noted in `SysID_chassis.m` and `run_balancingRobot_sim.m`. The new design uses measured λ and c |
| 9 | ⚠️ Tipping rate λ ≈ 5.7–7.3 /s measured, against 4.47 in the model. Coupling c ≈ 0.18 measured, against 0.234 | `DIAG_TEST 2` free-fall; hands-off balance segments | Design uses λ = 6.5, c = 0.18 |
| 10 | ❌ KF θ̇ = `xhat[0]·GYRO_SCALING_FACTOR(2)`, and the KF bias state (τ ≈ 10.7 s) absorbs handling transients (0.1–0.25 rad/s offset) | `DIAG_TEST 1/2` logs (gyro vs KF) | θ̇ = gyro − bias frozen at rest after boot |
| 11 | ❌ KF θ follows the accelerometer with τ ≈ 26 ms, so the robot's own acceleration corrupts it (up to 0.4 rad lag while falling) | `DIAG_TEST 2` log, θ_kf vs integrated gyro | Complementary filter with τ = 1 s |
| 12 | ⚠️ IMU on flexible header pins (≈7° of play) | User inspection after the `DIAG_TEST 1` offset | Glued. `IMU_THETA_OFFSET` −0.206 → −0.1791 |
| 13 | ⚠️ The velocity-input LQR has `U_MAX` 50, but the wheel tops out at about 6.6 rad/s | Trace saturation | `U_MAX` = 6 |

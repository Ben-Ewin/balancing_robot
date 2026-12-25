# Bring-up timeline: from the submitted project to a balancing robot

This is the full history of the work done on this folder after the MCHA3500 submission,
in order. It covers three Claude Code sessions ("agents") between 2026-12-20 and
2026-12-22. For each step it records **what was found, what was changed, and what effect
it had on the robot**. Times are local (UTC+11).

Sources:

- the three session transcripts in `~/.claude/projects/-home-ben-Code-C---Balancing-robot/`
  (`a776ffba…`, `919d3ae6…`, `2b004a23…`);
- a file-by-file diff of this folder against the original course copy in
  `~/Documents/Uni/3rd year/MCHA3500/Project files/`;
- the serial and RAM traces and phone videos from each balance attempt. The session 3
  traces that are still useful are kept in [`logs/`](logs/README.md).

For the current firmware state and how to run it, see [README §8](README.md#8-hardware-bring-up--current-state).
This file is the history behind it.

---

## 0. Starting point: the submitted project

The original `Project files/` folder held the MATLAB design (model, system ID, LQR, Kalman
filter, simulation and PIL scripts), reports, and the submitted firmware
`MCHA3500_project_3429469_BenjaminEwin/stm32code_3429469/` (`src/` and `makefile` only).

As submitted, the firmware could not be built, and it would not have balanced:

| Problem in the submitted firmware | Found in |
|---|---|
| Not buildable: no `libraries/` (STM32Cube HAL, CMSIS, CMSIS-FreeRTOS, Unity), no `TM_MPU6050/` driver, no `RTE/`, no linker script | Session 1 |
| Controller was a placeholder **PID on the wrong state** (`error = 0 - x1`, where `x1` is the wheel angle φ, not the tilt θ) | Session 1 |
| IMU driver configured for **I²C1 on PB6/PB7**; the PCB wires the MPU-6050 to **I²C3 on PA8/PC9**. The IMU had never returned real data | Session 1 |
| Tilt angle formula `atan2(accX, accZ) − π/2`: wrong argument order (sign opposite to the gyro) and wrong offset | Session 1 |
| PWM at **~500 kHz** (prescaler 1, period 99) for an L298 that can switch at ~25 kHz at most; duty math assumed period 255 | Session 1 |
| Motor voltage `Vin = R_a·I_a + K_w·ω` used the noisy current sensor, which gave up to 1.8 V of phantom drive at rest | Session 1 |
| Estimator and controller ran at **50 Hz**, but the Kalman filter and LQR were designed for **200 Hz** | Session 1 |
| `K_w = 5.057` V·s/rad was **3.7× too large**. It came from a sysID fit that used the 5×-low speed below | Session 1 |
| `observer_speed` divided by a 100 ms period, but the code that computes it ran every 20 ms, so it read 5× low | Session 1 |
| The LQR's tilt-momentum state p_θ = M22·θ̇ + M21·ω was implemented as M22·θ̇ only (the M21·ω term was missing) | Session 3 |
| The model's chassis inertia double-counts mc·l² (M22 is 0.0538; the corrected value is 0.0419) | Session 3 |

### What is different from the original now (diff summary)

| Area | Change vs `Project files/` |
|---|---|
| Folder layout | Root `.m`/`.mat` files moved to [`matlab/`](matlab/); docs and images moved to [`reports/`](reports/). All are byte-identical to the originals, except the three below |
| `matlab/run_balancingRobot_sim_PIL.m`, `Sys_ID_get_motor_params.m`, `KF_ID_get_IMU_data.m` | Serial port changed from `COM7` to `/dev/ttyACM0` (session 1) |
| `matlab/SysID_chassis.m`, `run_balancingRobot_sim.m` | Comment added on the Jc double count (session 3, comments only) |
| `matlab/design_accel_input_LQR.m` | **New** (session 3): design of the controller now on the robot |
| `libraries/` | **New** (session 1): downloaded STM32CubeF4 v1.28.0 (trimmed, see `RESTORE.md`), CMSIS_5 5.3.0, CMSIS-FreeRTOS v10.0.1, Unity v2.5.2, and the CMSIS-DSP `.a` from CubeF4 v1.27.1 |
| `stm32code_3429469/RTE/`, `STM32F446RETx_FLASH.ld` | **New** (session 1): recovered from the course `lab3_template` |
| `stm32code_3429469/TM_MPU6050/` | **New** (session 1): Tilen Majerle's driver, with local fixes for I²C3, 100 kHz, DLPF, `Mem_Read` and failed-read handling |
| `src/controller.c/.h` | Rewritten (sessions 1–3): PID → LQR → angle-only → corrected LQR → **acceleration-input LQR** |
| `src/observer.c/.h` | 200 Hz period fix, wheel-B speed, speed-differencer reset, gyro-bias estimator, complementary-filter tilt (sessions 1–3) |
| `src/observer_task.c` | 200 Hz timer, RAM logging (later a ring buffer), arming gate, test modes `MOTOR_CHAR_TEST`, `VEL_STEP_TEST`, `DIAG_TEST` (sessions 1–3) |
| `src/motor.c/.h` | 10 kHz PWM, duty scale, `K_w` 1.38, `V_FRICTION` 2.9 V, inner wheel-speed PI loop, encoder pull-ups, `motor_encoder_reset` (sessions 1–2) |
| `src/IMU.c/.h` | Axis/sign fix, offset calibration, WHO_AM_I and keepalive, bus scan, I²C bus recovery (sessions 1, 3) |
| The `.zip` and `MCHA3500_project_…/simulation_3429469/` | Unchanged (the frozen submission) |

---

## Session 1 (agent `a776ffba`): 2026-12-20, 15:19 – 23:10

**Goal set by the user:** document the project, make it build on Linux, then get the
real robot balancing.

### 1.1 Documentation and folder audit (15:19 – 16:38)

- **Did:** read the whole project and wrote the first [README.md](README.md) (model,
  design, firmware, toolchain). Found that the generated `.d` files contain Windows paths
  to a course "MCHA Toolchain (Windows)" bundle with GCC 11.2.1. Confirmed this folder is
  a faithful copy of `Project files/`, not a scrambled one.
- **Changed:** moved the MATLAB files into `matlab/` and the reports into `reports/`.
  Recovered `RTE/` (FreeRTOS `port.c` and config, kernel V10.0.1) and the linker script
  from the course `lab3_template`.
- **Effect:** the folder was organised, but it still could not build (no libraries).

### 1.2 Libraries and toolchain (16:38 – 18:33)

- **Changed:** downloaded the exact library versions the makefile and `port.c` expect
  into `libraries/` (table above). STM32CubeF4 was trimmed from 874 MB to about 40 MB,
  and `libraries/RESTORE.md` explains how to get the rest back. Assembled `TM_MPU6050/`
  from upstream and enabled `#define STM32F4xx` in its HAL wrapper. Installed the xPack
  `arm-none-eabi-gcc` 11.2.1 (the course's exact version) and OpenOCD 0.12.0 in `~/opt`,
  without root, and added them to `PATH` in `~/.bashrc`.
- **Effect:** `make` built cleanly the first time (FLASH 22%, RAM 61%).

### 1.3 Getting the board to flash (18:33 – 19:06)

- **Found:**
  - USB enumeration failed (`error -71`) on two cables and two ports. The cause was the
    custom PCB plugged onto the Nucleo, loading the USB/power.
  - OpenOCD then needed udev rules (`LIBUSB_ERROR_ACCESS`), which the user installed.
  - Then "target voltage too low": jumper JP5 was on `E5V` with no PCB power.
- **Changed:** in the three MATLAB serial scripts, `COM7` → `/dev/ttyACM0`.
- **Effect:** the first successful flash ("Verified OK") came at 19:05.

### 1.4 First power-up: the controller did nothing (19:13 – 19:41)

- **Found:** with the PCB powering the board, the motors jittered at random and the
  controller output was always `u = 0`. There were two causes:
  - the PID used `x1` (wheel angle φ) as if it were tilt;
  - `Vin = R_a·I_a + K_w·ω` turned the current-sensor offset into phantom voltage.
- **Changed:**
  - `controller.c`: replaced the PID with the MATLAB LQR. The gains were recomputed in
    numpy (MATLAB is not on this machine): K = [−2.591, −124.14, −305.79, −1]; the p_θ
    gain was folded into θ̇ as −305.79·M22 = −16.45. Also added a fall cutoff
    (|θ| > 0.6 rad) and a `U_SIGN` switch.
  - `motor.c`: changed to `Vin = K_w·ω` only.
  - `observer_task.c`: added a 0.5 s arming delay.
- **Effect:** no more jitter at rest. The motors still did not respond to tilt.

### 1.5 The IMU had never worked (19:44 – 20:25)

- **Found:** θ sat near −π/2, so the fall cutoff kept the drive off. Several fixes did not
  change the readings, so the agent dumped the raw values: they were frozen or followed a
  sawtooth, and were byte-identical across reflashes. A WHO_AM_I read returned `0x00`,
  and a bus scan found **no device**. The PCB netlist (KiCad) showed the IMU on
  **PA8/PC9 = I²C3**, not I²C1. After the pin fix the device ACKed, but register reads
  still failed at 400 kHz.
- **Changed (in `TM_MPU6050/` and `IMU.c`):**
  - I²C1 → **I²C3**;
  - 400 kHz → **100 kHz**;
  - `TM_I2C_Read/ReadMulti` → `HAL_I2C_Mem_Read`;
  - the DLPF register is now written (44 Hz);
  - added `IMU_whoami`, `IMU_connected` and a bus scan;
  - tilt changed to `atan2(accZ, accX)` (sign now matches the gyro), with
    `IMU_THETA_OFFSET = −0.206` calibrated at upright.
- **Effect:** WHO_AM_I read `0x68`, the gravity vector was clean and steady, and θ read
  ≈ 0 at upright and tracked tilt. **This was the first time the robot had a working
  tilt sensor.**

### 1.6 Bench test of the LQR, then angle-only mode (20:25 – 21:05)

- **Found:**
  - With the wheels off the ground, `u` stayed pinned at +50: with nothing to push
    against, the φ and ∫φ terms wind up.
  - At one boot θ froze at exactly 0.206. The MPU had stayed in sleep mode.
- **Changed:**
  - `CTRL_USE_POSITION 0`, an **angle-only** bring-up mode (θ and θ̇ only);
  - `ReadAll` now keeps the last good sample when a read fails, with an `i2cerr` counter;
  - an IMU keepalive that re-initialises the MPU if it is asleep.
- **Effect:** `u` crossed zero at upright with the right sign, and the wheels drove the
  right way to catch the robot. On the ground it pushed in the right direction but fell.

### 1.7 PWM frequency bug (21:19 – 21:27)

- **Found:** the L298 was driven at ~500 kHz with a duty centre of 127 on a period of 99.
  So it never got proportional drive, and the duty scale was 2× wrong.
- **Changed (`motor.c`):** prescaler 38 and period 255 (10 kHz); duty = V·127.5/Vbatt,
  clamped to ±127; a fallback when the battery reading is invalid.
- **Effect:** the drive became proportional. The robot held near upright for about 2.6 s
  **while the user was holding it**, and fell on release.

### 1.8 Motor characterisation (21:28 – 22:06)

- **Found:** `K_w = 5.057` meant full voltage was reached at ω ≈ 2.4 rad/s, i.e. at about
  1° of tilt, so the drive was effectively bang-bang. Live serial was garbled under
  motor drive.
- **Changed:** temporarily scaled the angle-only gains down. Added `MOTOR_CHAR_TEST`, an
  open-loop 4/8/12 V staircase with the wheels free.
- **Effect (measurement):** **V ≈ 1.38·ω + 2.9**, top speed 6.6 rad/s, about 60 ms to
  reach speed. The motor is fast enough; the calibration was the problem.

### 1.9 Firmware-vs-design audit (22:11 – 22:34)

- **Did:** at the user's request, switched method to *verify everything before tuning;
  log traces to files and pair them with phone video*. Wrote
  [FIRMWARE_VERIFICATION.md](FIRMWARE_VERIFICATION.md): every constant checked against
  MATLAB.
- **Found:**
  - **The 50 Hz vs 200 Hz rate mismatch.** The KF `Ak`/`Kb` reproduce exactly with
    T = 0.005.
  - `K_w` 3.7× too large.
  - The friction dead band (2.9 V) was not compensated.
  - `observer_speed` read 5× low.
  - The LQR gains themselves were correct (continuous-time `lqr`).

### 1.10 Fixes plus RAM logging (22:34 – 23:10)

- **Changed:**
  - timer 20 ms → **5 ms** and `CTRL_T` → 0.005;
  - **`K_w` 1.38** plus a **`V_FRICTION` 2.9 V** sign-dependent feed-forward;
  - `OBSERVER_PERIOD` → 5 ms;
  - **RAM logging at 200 Hz**, dumped over serial after a fall;
  - full LQR switched back on;
  - `motor_encoder_reset()` and `ctrl_set_z(0)` when recording starts (the position
    reference becomes the release point).
- **Found:** the board then booted silent. Over SWD the CPU was stuck in
  `I2C_WaitOnFlagUntilTimeout`: a latched I²C bus inside `IMU_init()`, before the RTOS
  starts, so the timeout never fires. Only a PCB power cycle clears it.
- **Changed:** `IMU_i2c_bus_recovery()` (9 SCL pulses, a STOP, and a peripheral reset)
  at boot and in the keepalive.
- **Effect:** the boot was robust again, and the logged `u` was proportional and
  correctly signed. No clean ground test happened. The session ended by writing README §8
  as a handoff and saving the memory notes.
- **Process lesson recorded:** wait for the user to set up before starting a capture.

---

## Session 2 (agent `919d3ae6`): 2026-12-21, 07:22 – 10:23

**Goal set by the user:** review the progress and continue toward balancing.

### 2.1 Review and the inner velocity loop (07:22 – 07:45)

- **Did:** checked every fix §8 claimed against the source, and did a build.
- **Changed:**
  - `motor.c`: an **inner wheel-speed PI loop** in `motor_apply_speed`: feed-forward
    `K_w·ω` + `KP_V`(1.5)·e + `KI_V`(15)·∫e + friction feed-forward, with anti-windup,
    switched by `VEL_LOOP_ENABLE`;
  - `motor_vel_loop_reset()` at each attempt;
  - wheel-B speed (`observer_speed_B`) added, and the log columns became
    `i,theta,thetadot,ucmd,phi,wmeasA,wmeasB`;
  - `MOTOR_CHAR_TEST` dwell times rescaled for 200 Hz;
  - an offline analyser `analyze_trace.py` (in that session's scratchpad, now gone).
- **Effect:** builds; RAM 79.5%.

### 2.2 Test A: wheel-speed tracking, and the encoder B repair (07:49 – 09:16)

- **Changed:** `VEL_STEP_TEST`, a 0/1/3/5/−3 rad/s staircase through the PI loop with
  the wheels free.
- **Found:**
  - Wheel A tracked to within 1–6%. **Encoder B gave zero edges.**
  - The user found and fixed bad pins to motor B (the encoder's power LED came back on).
  - Then PC3 chattered (3.6× too many edges). With `GPIO_PULLUP` enabled the chatter
    stopped and PC3 went completely static, which showed the line was **open-circuit**.
    The user repaired the PC3 connection.
- **Changed:** encoder inputs `GPIO_NOPULL` → **`GPIO_PULLUP`** (kept).
- **Effect:** both wheels tracked to within 3–8% with low jitter; wheel B reads with
  inverted sign (mirror mounting). **One shared PI loop is enough.**
- **Process lesson recorded:** never ask for a physical action and take the measurement
  in the same turn. One reading was invalid because of this, and was discarded.

### 2.3 Balance attempts (09:21 – 10:23)

| Attempt | Controller | Result (trace + video) |
|---|---|---|
| 2-1 | full LQR | While held, the controller drove the wheels and φ wound up to +5 rad. On release it was already rolling and **fell 0.26 s** after release |
| 2-2 | angle-only (−15, −7) | The log looked like 4 s of balance, but the video showed fingertips on top for most of it: **about 0.5 s truly hands-off**. The serial dump was lost; **the log was recovered from RAM over SWD** |
| 2-3 | angle-only (−30, −12) | Released while already falling (θ̇ = −1 rad/s at arming); **13 samples**, inconclusive |

- **Also:** the user asked whether MPC would make tuning easier. The agent's answer: no.
  Near upright an unconstrained MPC is the same LQR, and the blockers were hardware and
  calibration.
- **Process lesson:** a trace alone cannot tell "balancing" from "hand on the robot";
  each trace has to be read alongside the video.
- **Session ended** with the robot balancing at best ~0.5 s hands-off.

---

## Session 3 (agent `2b004a23`): 2026-12-22, 15:26 – 17:08

**Goal set by the user:** work out where the design is up to and what needs to be done.

### 3.1 The missing M21·ω term (15:26 – 15:41)

- **Found:** the encoder measures φ **relative to the chassis**, which is the model's φ,
  so that part was fine. But the firmware formed p_θ as M22·θ̇ only. The design's
  p_θ = M22·θ̇ + **M21·ω**, so the measured wheel-speed feedback term
  K_pθ·M21 ≈ −3.86 was missing. Linear analysis showed the angle-only law (sessions 1–2)
  is **structurally unstable**: it always has a real right-half-plane pole at
  1.6–2.2 /s, which explains the ~0.5 s best result.
- **Changed (`controller.c`):** `M21` constant; `ctrl_set_omega(observer_speed)`; full
  LQR with the M21·ω term (`CTRL_USE_POSITION 1`).
- **Effect (attempt 3-1):** held for **1.9 s**, but with the wheels at flat-out speed
  (`U_MAX` was 50), then fell.

### 3.2 Arming gate and command limit (15:43 – 15:47)

- **Changed:**
  - `U_MAX` 50 → **6** (the real top speed);
  - an **arming gate**: |θ| < 0.05 and |θ̇| < 0.30 for 60 samples (0.3 s) before it arms;
  - on arming, reset the encoder, the speed differencer (`observer_speed_reset`), the
    controller and the PI loop.
- **Effect (attempt 3-2):** **ran away to the speed limit within 15 ms**. The positive
  wheel-speed feedback (+3.86·ω) amplified the encoder's 0.64 rad/s speed quantum, slip
  and estimator lag.

### 3.3 Model check and diagnostic test modes (15:51 – 16:20)

- **Did:** reviewed the model.
  - `SysID_chassis.m` fits θ̈ = −(m·g·L·sinθ + c·θ̇)/Jc, so the fitted Jc is about the
    **pivot**, and the model then adds mc·l² again: M22 is 0.0538, corrected 0.0419;
    λ is 4.47 /s, corrected 5.07 /s.
  - The user asked about MPC again. The answer was to measure the plant first.
- **Changed:** `DIAG_TEST` modes in `observer_task.c`:
  - `1` = stationary: motors off, 10 s at 100 Hz;
  - `2` = reaction: a ±1.5 V buzz as the release cue, then a ±20 rad/s² wheel-acceleration
    ramp at 0.25–0.55 s;
  - both run once per boot.
- **Found (stationary test):** the estimator was clean at rest. θ at "vertical" read
  +0.125 rad. The user reported **the IMU sits on flexible header pins (about 7° of
  play)**.
- **Changed:** the user glued the IMU down. `IMU_THETA_OFFSET` −0.206 → **−0.1791**
  (repeatable to 0.0003 rad).

### 3.4 Reaction tests: estimator problems (16:20 – 16:37)

- **Found (reaction test 1, 16:21):**
  - **Free-fall tipping rate λ ≈ 5.7–7.3 /s** with the wheels locked. The model says
    4.47 (5.07 corrected).
  - The steady-state KF's gyro-bias state (10.7 s time constant) absorbed handling
    transients, which left a 0.1–0.25 rad/s offset in θ̇. The firmware also multiplied
    the KF rate by `GYRO_SCALING_FACTOR` 2.
  - The user's grip changed at the release cue, so the coupling c was not measured.
- **Changed (16:27, `observer.c`):** θ̇ = gyro − **frozen bias**. The bias is learned over
  1 s windows with peak-to-peak under 0.01 rad/s while the robot lies still after boot,
  and arming waits for `gyro_bias_valid`. The robot is booted lying flat, then stood up.
- **Found (reaction test 2, 16:35):** the KF tilt trusts the accelerometer with a 26 ms
  time constant, so the robot's own acceleration corrupted θ (up to 0.4 rad of lag while
  falling). A fingertip stayed on the chassis again, so c was still not measured.

### 3.5 Complementary filter and the acceleration-input LQR (16:37 – 16:52)

- **Did:** redesigned the controller so the wheel speed is a state and the controller
  integrates its own acceleration command. This removes the measured-speed positive
  feedback entirely. States [φ, wc, θ, θ̇, ∫φ], Q = diag(1, 1, 1000, 1, 1), R = 1. Checked
  in a discrete-time simulation with a one-tick delay, the encoder speed quantum and a
  30 ms wheel lag. MATLAB version:
  [`matlab/design_accel_input_LQR.m`](matlab/design_accel_input_LQR.m).
- **Changed (16:37):**
  - `observer.c`: θ = **complementary filter** (τ = 1 s) of gyro and accelerometer. The
    KF outputs are kept in the log only.
  - `controller.c`: `CTRL_ACCEL_INPUT 1`: a = −K·x, wc += a·T, clamped to ±6, u = wc.
  - **v1 gains**, designed for λ = 6 and c = 0.42.
- **Effect (attempts 3-3 and 3-4, 16:40–16:41):** a growing ~1 s oscillation, then a fall
  after about 1.65 s. In the video the hand is on top until 6.1 s and the robot stands
  alone until 7.0 s. That hands-off stretch gave the first clean measurement of the
  **coupling c = M21/M22 ≈ 0.15–0.23 (fit 0.18)**, against the model's 0.23 (0.30
  corrected). In the linear model the v1 gains are unstable at c = 0.18 (+1.7 /s).
- **Changed (16:50):** **v2 gains**, designed for λ = 6.5 and c = 0.18:
  K = [−2.725, −3.212, −674.1, −103.6, −1]. They stay stable for c = 0.14–0.22 over
  λ = 5.5–8.5.
- **Effect (attempt 3-5, 16:52):** **balanced for 4.7 s hands-off, until the 1000-sample
  log filled and cut the motors** (as designed at the time).

### 3.6 Ring-buffer log: the first sustained balance (16:54 – 17:08)

- **Changed (`observer_task.c`):** `LOG_RING` keeps driving after the log fills and
  keeps the last 1000 samples; the dump reports `balanced_s`.
- **Effect (attempt 3-6):** **balanced 250.36 s hands-off** until the user tipped it
  over. The last 5 s show:
  - a steady limit cycle with a period of 0.62–0.68 s;
  - θ from −0.007 to +0.026 rad;
  - φ ±0.2 rad (±1.4 cm of travel), and the commanded speed u between −2.7 and +1.7 rad/s;
  - wheel A stopped in 17% of samples, which points at the friction feed-forward and
    stiction as the cause of the limit cycle;
  - a disturbance at 248.4 s was rejected.

### 3.7 Documentation (17:08 →)

- Rewrote README §8 for the current state, added this timeline, added the MATLAB design
  script and the Jc notes, and updated FIRMWARE_VERIFICATION.md.

---

## Session 4 — 2026-12-23: limit-cycle analysis and housekeeping (offline)

No hardware runs. Started on the README §8.9 to-do list.

- **Limit cycle: gearbox backlash is the leading suspect, not friction.** Analysis is in
  [`analysis/limit_cycle_backlash.py`](analysis/limit_cycle_backlash.py), run on the first
  590 rows of the 250 s trace (before the push).
  - The logged command obeys the firmware law (residual 0.5 vs 14.6 rad/s² rms). The
    actuator fits τ ≈ 10 ms plus one sample.
  - At the cycle frequency (0.71 s), the tilt-per-wheel-speed is 0.56× the model with
    −26° of extra phase.
  - A nonlinear simulation with friction, stiction and quantization does not oscillate.
    With backlash of half-width about 0.08 rad at the wheel, it matches the gain, phase,
    period and amplitude.
  - On that model, fading or lowering `V_FRICTION` makes it worse, and backlash
    inversion cuts it about 5×.
  - **Needs confirming:** measure the wheel's free play against the encoder.
- **Housekeeping (built, not flashed):** `getRotation` prints its `int32_t` counts
  correctly; `observer_speed_B` is sign-corrected (`ENC_B_SIGN`); the RAM log is
  scaled int16 (RAM 88.7% → 74.9%, dump format unchanged).

### 4.1 Battery sense was reading a floating pin (2026-12-23, hardware connected)

- Adding the low-battery cutoff showed `getADC` reading 19.6–22.9 V from a 3S pack. The
  KiCad netlist puts the divider (R1 10k / R2 3.8k, node BMS) on **PA4**. The firmware read
  ADC ch 14 = **PC4** (GPIO8, not connected), with the scale written `10 + 3.9/3.9` = 11.
  Every other Nucleo pin matches the netlist.
- `motor_duty_from_voltage()` divides by this reading, so since bring-up the motors have
  had about 12.38/21.2 = 0.58× the commanded volts, with about 8% gain noise per sample.
  `K_w` 1.38 and `V_FRICTION` 2.9 were measured in those units.
- Fixed: PA4, ratio 13.8/3.8 plus 0.4 V for D2, one conversion per tick, filtered
  (τ 20 ms for duty, 2 s for the low-battery logic). Real reading 12.38 V, steady to 1 mV.
  The volt constants were scaled by 0.584 to keep the tuned behaviour. A finer
  `MOTOR_CHAR_TEST` is ready for re-measuring them.
- MATLAB `design_accel_input_LQR.m` was run, and it reproduces the firmware gains.
- Backlash hand test: about 3 mm of free play at the tread (0.044 rad), of which the
  encoder sees 0.006 rad. In the model that gives the cycle's shape but only about ⅕ of
  its size.
- Balance run (14:11, battery fix): 71 s until tipped by hand. The limit cycle is
  unchanged. (The tip-over θ̇ steps were first misread as backlash jolts.) The model says
  U_MAX 6 survives ≤0.75 rad/s kicks and 10 survives ≤1.3.
- The IMU I²C init hung at boot once (14:22), and an SWD reset cleared it. A PCB-only
  power-cycle does not reset the Nucleo, because USB keeps it powered.
- Motor re-measured in real volts (14:33): V = 0.848·ω + 1.87; set in `motor.c`.
- Balance run (14:39, measured `K_w`): 62 s until tipped by hand. The mean θ had drifted to
  +0.049 with ∫φ at its clamp. The battery had been refitted (it is friction-held), so the
  centre of mass moved.
- `IMU_THETA_OFFSET` re-trimmed −0.1791 → −0.1301. The IMU init hung again after the flash,
  and an SWD reset cleared it (2 of 3 recent boots after a flash). Balance run (16:02):
  **207 s** until tipped by hand, mean θ +0.006, φ held near its start, sway unchanged.
- `U_MAX` 6 → 9, and the IMU init moved into the observer thread (the HAL tick only runs
  under the scheduler, so the I²C timeouts never expired in `main()`). Push test (16:19):
  three forward pushes up to θ̇ 1.28 rad/s all recovered. After the third, the robot rolled
  ~28 cm; the position terms then drove it back at the −9 rad/s limit while it leaned back,
  and it fell backwards on the return. The position loop needs its own speed limit.
- Moving-target position loop (sim: `analysis/moving_target_sim.py`). Run (16:46): 103 s,
  came back to its start after a push; mean θ −0.030 (battery shifts slightly in its mount).
  Wheel B was open-loop (one PI on encoder A, same volts to both) and ran 8–11% fast, so the
  robot turned. Per-wheel PI loops + heading hold (`motor.c`), verified wheels-off (17:01),
  then on the floor (17:07): 45 s, no visible turning, A−B within ±0.016 rad through a push.
- `Z_MAX` 20 → 40 (17:12): an off-centre push did not turn it and it drove home from
  ~18 cm; a forced twist was only partly undone, because encoder heading cannot see tyre
  slip. Gyro-axis test (17:23, motors off): yaw is gyro X, left positive, drift tiny. Plan
  for gyro heading in README §8.9 item 5; it needs the wheel diameter and track width.
- Measured (23:20): wheels 68.5 mm across. **The model's r = 0.0685 m was the diameter**, so
  r = 0.03425 m. Distances quoted before then were 2× too large and have been halved. The
  gains use the measured λ and c, so they are unaffected. The corrected model now nearly
  matches the measurements (λ 5.94 against 6.5, c 0.165 against 0.18). Track 230 mm.
- Gyro heading hold (`motor.c`, `HEAD_GYRO_*`): ψ from gyro X, and a slow outer loop
  (K = 1 /s) moves the encoder hold's target. Roll test (23:30, motors off): the encoder
  yaw has the gyro's sign and reads 0.9× as much. Balance run 4-8 (23:40): 16 s; a 34°
  hand twist (tyres slid; encoder yaw only +0.08) was turned back to −0.03 rad within 2 s
  by the wheels.
- Backlash inversion (`controller.c`, `BL_*`), simulated first in
  `analysis/backlash_comp_sim.py`. Run 4-9 (23:55) with `BL_B` 0.015: 41 s. The sway
  doubled (θ p-p 0.057 against 0.025–0.028), with a jolt and a fresh reversal at each
  kick. The dead zone at a reversal must be under about 0.01 rad, too small to cause the
  sway, so backlash is probably not the cause. Turned off (`BL_B` 0); the code is kept.
- `CF_TAU` 1 → 3 s (run 4-10, 12-24 00:10), to test whether wheel acceleration leaking in
  through the accelerometer drives the sway. Offline, τ = 3 cuts that error at the sway
  frequency from 0.0022 to 0.0007 rad. On the robot the sway did not shrink (gyro θ̇ std
  0.14 against 0.10, same period), so the leak is ruled out; back to 1 s. Mean θ −0.043:
  the battery has probably shifted again. The sway investigation is paused (±0.7 cm,
  harmless).

## All balance attempts at a glance

| # | When | Controller | Hands-off result | What it taught |
|---|---|---|---|---|
| 1-a | 12-20 21:03 | LQR, 500 kHz PWM, K_w 5.06 | fell on release | drive not proportional (PWM bug) |
| 1-b | 12-20 21:27 | angle-only, 10 kHz PWM | fell on release | saturation at 1° of tilt (K_w) |
| 1-c | 12-20 21:56 | angle-only, scaled gains | fell; serial garbled | need RAM logging and the rate fix |
| 2-1 | 12-21 09:24 | full LQR, 200 Hz, PI loop | 0.26 s | windup while held |
| 2-2 | 12-21 09:59 | angle-only −15/−7 | ~0.5 s | angle-only is unstable; check traces against video |
| 2-3 | 12-21 10:21 | angle-only −30/−12 | — (bad release) | arming needs a θ̇ check |
| 3-1 | 12-22 15:40 | LQR with M21·ω | 1.9 s, wheels flat-out | M21 term matters; U_MAX too high |
| 3-2 | 12-22 15:46 | + arming gate, U_MAX 6 | ran away in 15 ms | positive speed feedback is not workable |
| 3-3/3-4 | 12-22 16:40 | accel-input v1, complementary filter, frozen gyro bias | growing 1 s oscillation, ~1 s hands-off | measured c ≈ 0.18 (design assumed 0.42) |
| 3-5 | 12-22 16:52 | accel-input v2 | 4.7 s (log cut motors) | it works |
| 3-6 | 12-22 16:55 | accel-input v2, ring log | **250 s** | small limit cycle remains |
| 4-1 | 12-23 14:11 | + battery-sense fix (real volts) | 71 s, tipped by hand | limit cycle unchanged |
| 4-2 | 12-23 14:39 | + measured K_w / V_FRICTION | 62 s, tipped by hand | battery refit moved the balance point |
| 4-3 | 12-23 16:02 | + IMU offset re-trim | **207 s**, tipped by hand | drift fixed; sway unchanged |
| 4-4 | 12-23 16:19 | + U_MAX 9, push test | 10 s, 3 pushes recovered; fell on the run-back | position terms saturate the wheels |
| 4-5 | 12-23 16:46 | + moving target | 103 s, returned after a push; tipped by hand | run-back fixed; wheel B open-loop → turning |
| 4-6 | 12-23 17:07 | + per-wheel PI, heading hold | 45 s, tipped by hand; no turning | heading hold works |
| 4-7 | 12-23 17:12 | + Z_MAX 40 | 27 s, off-centre push recovered; tipped by hand | encoder heading misses tyre slip |
| 4-8 | 12-23 23:40 | + gyro heading hold | 16 s; 34° twist undone in 2 s; tipped by hand | gyro heading works |
| 4-9 | 12-23 23:55 | + backlash inversion `BL_B` 0.015 | 41 s, tipped by hand; sway doubled | backlash is not the main cause; turned off |
| 4-10 | 12-24 00:10 | `BL_B` 0, `CF_TAU` 1 → 3 s | 35 s, tipped by hand; sway not smaller | the accelerometer leak is not the cause; back to 1 s |
| 5-1 | 12-24 00:57 | drive layer, serial drive script | spin about the centre (ψ 1.53); straight moves ~2 cm and 0 | φ was wheel A only; now the mean of both wheels |
| 5-2 | 12-24 01:06 | + φ mean, extended `status` | ~17 cm forward, not back; spin fine | robot pinned 2 rad from the target with z frozen while sliding |
| 5-3 | 12-24 01:14 | + z integrates while sliding | no straight travel either way; spin fine | the balance point is off ~2° and moves; the drive command is worth < 1° (paused: secure the battery) |
| — | 12-24 11:40–21:55 | battery secured; Pico VSYS wired to TP6 | motors dead, TP6 7.85 V | U2 (AMS1117-5.0) failed, ~36 Ω in to out; replaced, all checked |
| 5-4 | 12-24 22:02 | battery secured, new U2; standing 120 s then the drive script | stood within ±1.3 cm; forward lagged until the spin, back 15 cm worked; 305 s, tipped by hand | balance point fixed; forward breakaway is next |
| 5-5/5-6 | 12-25 | U2 → LM7805, Pico fitted; log + φref/wref/z, then the drive freeze; `drive 0.05 0` 4 s | 4–6 cm of 20, pinned 2 rad behind; extra lean 1–1.3° while crawling | the drive command cannot ask for the lean it needs |
| 5-7 | 12-25 | facing the PC | same lag; standing z −10 | the cable is not the lag |
| 5-8/5-9 | 12-25 | cable held up; forward, then back | forward lag; back did not move, rocking ±1 rad/s; standing z −1 | cable shifts the balance point; resistance both ways |
| 5-10/5-11 | 12-25 | lean feed-forward 1.2°, 1.8° | 17 cm; 1.8° ran ahead then stuck at φ ≈ 1.7 for 2 s | position-dependent: the wheels |
| — | 12-25 | **loose wheel screw found, tightened** | | |
| 5-12 | 12-25 | `leanff 0` | 22 cm of 20; broke free after 1.2 s, then rolled at 2.2 rad/s; no rocking | the loose wheel was the main cause |
| — | 12-25 | standing ×3, then joystick-style bursts at `leanff` 0 and 0.8 | standing z −9.3, −4.5, ~0 (trend); held ±7–8 mm. 0.8°: forward 6 of 7.5 cm, back 2.5–3, turns shift ±5 cm | default 0.8°; check cold-start z and wheel friction next |
| — | 12-25 late | Bluetooth remote on the bench (two Pico Ws, joystick), robot lying flat | all stick directions, press-to-stop and remote-loss stop correct | fixed an STM32 HardFault (Pico-link stack overflow on `status`), dropped bytes on the PIO receive, and a robot-Pico crash on a bad line |
| R-1 | 12-25 late | first floor drive with the remote | handled well; turned right with the stick centred; 90 s, tipped by hand | bad stick zero at power-up; zero check and hold-to-re-zero added |
| R-2 | 12-26 | second floor drive | centred = 0/0; heading held 0.2° over 31 s, position 1 cm; drove ±25 cm, turned 85° both ways; 46 s balanced in the dump window, tipped by hand | remote driving works |

## Working method that emerged

1. **Verify before tuning.** Most of the failures were plumbing: pins, PWM, rate,
   calibration and estimator. None of them was in the gains.
2. **Log to RAM and dump after the fall.** Live serial garbles under drive and overruns
   the loop. If the serial dump is lost, the RAM can be read over SWD.
3. **Pair every trace with a phone video.** Hand contact looks like balancing in θ.
4. **Wait for the operator.** Never start a capture or measure in the same turn as asking
   for a physical action.
5. **Measure the plant when the model disagrees.** λ and c from short hardware tests were
   what made the final design work.

# MCHA3500 Self-Balancing Robot

Coursework and project files for a two-wheeled, inverted-pendulum **balancing robot**
built around an **ST Nucleo-F446RE** (STM32F446RE, Cortex-M4F) board for the 3rd-year
mechatronics course **MCHA3500** (University of Newcastle).

The work is split into two cooperating halves:

| Half | Tool | Role |
|------|------|------|
| **MATLAB** ([`matlab/`](matlab/)) | MATLAB (Symbolic Math + Control System toolboxes) | Derive the dynamic model, identify physical parameters, design the LQR + Kalman filter, and simulate the closed loop. |
| **STM32 firmware** ([`MCHA3500_project_3429469_BenjaminEwin/stm32code_3429469/`](MCHA3500_project_3429469_BenjaminEwin/stm32code_3429469/)) | GNU Arm Embedded toolchain + FreeRTOS | Run the estimator and controller on the board in real time, drive the motors, and expose a serial command line for testing. |

The two are linked by a **Processor-in-the-Loop (PIL)** workflow: MATLAB simulates the
plant while the real STM32 computes the control action over a serial link, so the
embedded control code can be validated against the model before the robot is let loose.

> ### ✅ Balancing on hardware (2026-12-22): see [§8](#8-hardware-bring-up--current-state)
> The robot balanced hands-off for 250 s on 2026-12-22. **If you are continuing this work,
> read [§8](#8-hardware-bring-up--current-state) first.** It covers the firmware as it is
> now: the acceleration-input LQR, the new estimator, the test modes and the remaining tuning.
> [`BRINGUP_TIMELINE.md`](BRINGUP_TIMELINE.md) has the full history: what each work
> session found and changed, and what every balance attempt did.
> [`FIRMWARE_VERIFICATION.md`](FIRMWARE_VERIFICATION.md) checks each constant against MATLAB.
> **Note:** §3 describes the *submitted* MATLAB design, and §4.3/§4.4 the *submitted*
> firmware (50 Hz, PID placeholder). §8 supersedes both for the robot as it is now.

> **Provenance.** This directory is a complete, faithful copy of the course's
> `…/MCHA3500/Project files/` folder — it was *not* scrambled in the move to Linux. It has
> since been tidied: the MATLAB scripts and datasets were grouped into [`matlab/`](matlab/)
> and the write-ups/figures into [`reports/`](reports/). A frozen snapshot of the submitted
> project lives under
> [`MCHA3500_project_3429469_BenjaminEwin/`](MCHA3500_project_3429469_BenjaminEwin/)
> (also packaged as the `.zip`); its `simulation_3429469/` copies are byte-identical to the
> working copies in `matlab/`.

---

## 1. Directory layout

```
Balancing robot/
├── README.md
├── BRINGUP_TIMELINE.md               # history of the hardware bring-up, session by session
├── FIRMWARE_VERIFICATION.md          # firmware constants checked against the MATLAB design
├── logs/                             # raw balance/test traces from the bring-up (see logs/README.md)
│
├── matlab/                           # MATLAB design & analysis (code + data together)
│   ├── class*.m                      #   dynamic models + LQR controller class
│   ├── *SysID*/Sys_ID_*/motorSysID*  #   system-identification scripts
│   ├── KalmanFilter.m, gyroCalcMeanVar.m, Linearise_velocity_system.m
│   ├── run_balancingRobot_sim*.m     #   closed-loop sim + PIL driver
│   ├── design_accel_input_LQR.m      #   design of the controller now on the robot (§8.2)
│   └── *.mat                         #   captured datasets (IMU, motor, chassis)
│
├── reports/                          # Write-ups and figures
│   ├── MCHA3500 report_draft*.docx
│   ├── ENGG3500 robot demo.docx
│   ├── *.jpg / *.png                 #   robot / scope captures
│   └── mcha3500_report_template/     #   LaTeX report template (UoNMCHA class)
│
├── KF example/                       # Stand-alone in-class Kalman-filter teaching demo
│
├── libraries/                        # Vendored build dependencies (downloaded — see §6)
│   ├── STM32Cube_F4_FW/              #   ST HAL + CMSIS DSP + F446 device headers (CubeF4 v1.28.0)
│   ├── CMSIS_5/                      #   ARM CMSIS core/RTOS2 headers (5.3.0)
│   ├── CMSIS-FreeRTOS/              #   FreeRTOS kernel + CMSIS-RTOS2 port (v10.0.1)
│   └── Unity/                        #   unit-test framework (v2.5.2, only for host tests)
│
├── MCHA3500_project_3429469_BenjaminEwin/   # Submitted project snapshot
│   ├── 3429469_gitLog.txt            #   commit history of the project
│   ├── MCHA3500_report_*.pdf         #   final report
│   ├── simulation_3429469/           #   frozen copy of the MATLAB design files
│   └── stm32code_3429469/            #   the embedded firmware (see §4)
│       ├── makefile                  #   build + flash rules (arm-none-eabi-gcc / OpenOCD)
│       ├── STM32F446RETx_FLASH.ld    #   linker script (recovered — see §6)
│       ├── RTE/                      #   FreeRTOS config + Cortex-M4 port (recovered — see §6)
│       ├── TM_MPU6050/               #   MPU-6050 I2C driver (downloaded — see §6)
│       └── src/                      #   application + driver C source
│
└── MCHA3500_project_3429469_BenjaminEwin.zip   # Zipped copy of the submitted project
```

> The `libraries/` tree sits at the project root because the makefile references it as
> `../../libraries/…` from the firmware directory. It and `TM_MPU6050/` were downloaded to
> restore the build (§6); they are not the student's own work.

Everything below refers to the `matlab/` copies; the `simulation_3429469/` copies are equivalent.

---

## 2. The physical model (MATLAB)

The robot is modelled as a **wheeled inverted pendulum** (a cart-pole in rotational
coordinates). The generalised coordinates are:

- `phi` – wheel / chassis rotation angle (drive angle)
- `theta` – tilt angle of the chassis body (0 = upright)

Three model classes capture increasing levels of abstraction:

| File | Description |
|------|-------------|
| [`matlab/classBalancingRobot.m`](matlab/classBalancingRobot.m) | Full non-linear model in **manipulator form**: mass matrix `M(q)`, Coriolis `C(q,dq)`, gravity `grav(q)`, damping `D`, plus kinetic (`T`) and potential (`V`) energy. State `x = [phi; theta; dphi; dtheta]`, input = wheel torque. |
| [`matlab/classBalancingRobotFlow.m`](matlab/classBalancingRobotFlow.m) | **Velocity-input** reformulation used for the actual design. State `x = [phi; theta; p_theta]` (`p_theta` = generalised momentum of the tilt DOF); the input is wheel **angular velocity `omega`** rather than torque. This matches how the motors are actually commanded. |
| [`matlab/classBalancingRobotLinear.m`](matlab/classBalancingRobotLinear.m) | Closed-form **linearisation about upright** (`A`, `B` matrices, plus reduced `A_vel`/`B_vel` for the velocity-input system). |

[`matlab/Linearise_velocity_system.m`](matlab/Linearise_velocity_system.m) symbolically
linearises the `classBalancingRobotFlow` model about the upright equilibrium to obtain the
`A`/`B` matrices used by the controller. `alpha` is a small fixed lean/offset angle of the
body relative to the wheel axis.

---

## 3. Control & estimation design (MATLAB)

### 3.1 LQR controller — [`matlab/classDiscreteLQRcontrol.m`](matlab/classDiscreteLQRcontrol.m)

A `handle` class implementing a **discrete LQR** controller in four selectable modes:

- `Regulation` – pure state feedback `u = -K·x` (gain via `lqrd`).
- `Reference` – adds feed-forward gains `N_x`, `N_u` to track a reference `y_ref`.
- `Integrator` – augments the plant with an integrator state `z` for zero steady-state error.
- `Reference_integrator` – reference tracking **and** integral action (the mode the project uses).

`controlInit_*` builds the augmented matrices and solves for `K`; `control(x)` returns the
control signal and advances the integrator state. The cost weights are set in the run
scripts (e.g. `Q = diag([1 10000 1 1])`, `R = 1`) — the large weight on `theta` prioritises
keeping the body upright.

### 3.2 Kalman filter — [`matlab/KalmanFilter.m`](matlab/KalmanFilter.m)

Estimates tilt angle and rate by fusing the **accelerometer-derived angle** (noisy but
drift-free) with the **gyroscope rate** (smooth but drifts). It:

1. Loads a captured IMU dataset (`IMU_data_1.mat`).
2. Corrects the accelerometer/pot angle offset using the first second of data.
3. Runs a Kalman filter whose process-noise covariance is parameterised through a
   **Cholesky factor** (so the optimiser can tune it while keeping the covariance
   positive-definite), via the local `runKF` helper.

The steady-state filter gains produced here are what get hard-coded into the firmware
observer (see §4.3).

- [`matlab/gyroCalcMeanVar.m`](matlab/gyroCalcMeanVar.m) characterises the gyro noise
  (sample mean & variance) from a stationary dataset — this feeds the Kalman
  measurement-noise model.
- [`KF example/`](KF%20example/) is a self-contained teaching demo of the Kalman filter
  (`inclass_demo_kf.m`, an optimised variant, `sample_c2d.m` for continuous→discrete
  conversion, and `kf_eg_data.mat`). It is independent of the robot.

### 3.3 System identification

| File | Identifies | Data |
|------|-----------|------|
| [`matlab/motorSysID_electrical.m`](matlab/motorSysID_electrical.m) | Motor **electrical** params `Ra` (armature resistance) and `Kw` (back-EMF/speed constant) by least-squares on `V = Ra·I + Kw·ω`. | `SYS_ID_motor_*Hz*.mat` |
| [`matlab/Sys_ID_get_motor_params.m`](matlab/Sys_ID_get_motor_params.m) | **Captures** the motor data live from the board over serial (drives the motor, logs V/I/ω). | writes `*.mat` |
| [`matlab/SysID_chassis.m`](matlab/SysID_chassis.m) | Chassis **pendulum** params (inertia `Jc`, CoM length `L`, damping `c`) by fitting a decaying-oscillation model to a free-swing test. | `chassisSwingData.mat` |
| [`matlab/KF_ID_get_IMU_data.m`](matlab/KF_ID_get_IMU_data.m) | **Captures** IMU angle/rate data live from the board for Kalman tuning. | writes `IMU_data_*.mat` |

The `*.mat` files in [`matlab/`](matlab/) are the datasets these scripts produced/consume.

> **Known issues found on hardware (2026-12-22, see §8).** The motor `Kw = 5.057` fit
> used a wheel speed the firmware reported 5× too low. The directly measured value is
> 1.38 V·s/rad, plus a 2.9 V friction dead band. The chassis `Jc = 0.021733` is the inertia
> about the **pivot**, because the swing model divides by Jc alone. The robot model then
> adds mc·l² a second time. Measured tipping rate and coupling (λ ≈ 6.5 /s, c ≈ 0.18) are
> what the running controller is designed on.
They are kept alongside the scripts so `load('…​.mat')` resolves with `matlab/` as the
MATLAB working directory (no path edits needed).

### 3.4 Simulation & PIL

- [`matlab/run_balancingRobot_sim.m`](matlab/run_balancingRobot_sim.m) — **pure MATLAB**
  closed-loop simulation. Builds the linearised `A`/`B`, initialises the LQR, then
  integrates the non-linear `classBalancingRobotFlow` plant with `ode45` while the MATLAB
  LQR supplies the control each step. Plots `phi`, `theta`, `dphi` and `u`.
- [`matlab/run_balancingRobot_sim_PIL.m`](matlab/run_balancingRobot_sim_PIL.m) — the
  **Processor-in-the-Loop** version. Identical plant simulation, but instead of computing
  `u` in MATLAB it sends the current state to the STM32 (`getControl x1 x2 x3`) over serial
  and reads back the control action the *firmware* computed. This validates the embedded
  controller against the model.

> Both PIL/capture scripts open the serial port as `serialport('COM7', 115200, …)` — a
> **Windows COM-port name**. On Linux change this to the device node (typically
> `/dev/ttyACM0`). See §6.

---

## 4. STM32 firmware (`stm32code_3429469/src/`)

A **FreeRTOS** application (CMSIS-RTOS2 API) for the STM32F446RE. The MCU clock is
configured to 100 MHz (`SystemClock_Config` in
[`main.c`](MCHA3500_project_3429469_BenjaminEwin/stm32code_3429469/src/main.c)).

### 4.1 Boot & task set-up — `main.c`

`main()` initialises the HAL and clock, then initialises hardware and task modules and
hands control to the RTOS scheduler:

```
HAL_Init → SystemClock_Config → osKernelInitialize
→ uart_init
→ observer_task_init, heartbeat_task_init, cmd_task_init
→ motor_PWM_init, motor_encoder_init, motor_current_init
→ IMU_init, ctrl_init
→ osKernelStart
```

### 4.2 Tasks & modules

| Module | Files | Responsibility |
|--------|-------|----------------|
| **UART driver** | `uart.c/.h` | Buffered serial over **USART2** (PA2/PA3 → ST-Link Virtual COM), 115200 baud. Retargets `printf`. |
| **Command line** | `cmd_task`, `cmd_line_buffer`, `cmd_parser` | A line-buffered serial **command shell** (see §4.4). |
| **Heartbeat** | `heartbeat_task`, `heartbeat_cmd` | Blinks the user LED as a liveness indicator; start/stop over serial. |
| **Observer** | `observer.c`, `observer_task.c` | The **real-time estimation + control loop** (see §4.3). |
| **Controller** | `controller.c/.h` | Computes the control action from the estimated state (see §4.3). |
| **Motor** | `motor.c/.h` | TIM3 4-channel **PWM** drive, quadrature **encoder** decode via EXTI, and **ADC** of motor currents / battery voltage. Converts a velocity command to a motor voltage using the identified `Ra`/`Kw`. |
| **IMU** | `IMU.c/.h` | MPU-6050 over I²C (via the `TM_MPU6050` driver): reads accel/gyro, converts to SI units, derives tilt angle with `atan2`. |
| **Pendulum** | `pendulum.c/.h` | ADC read of the angle potentiometer (used during earlier labs / chassis sys-ID). |
| **Data logging** | `data_logging.c/.h` | Periodic (200 Hz) logging of IMU / motor / pendulum data to serial via a function-pointer-selected log routine — feeds the MATLAB capture scripts. |
| **Dummy task** | `dummy_task.c/.h` | Scaffolding / scheduling placeholder. |

### 4.3 The estimation + control loop

The heart of the firmware is `observer_task.c`'s **timer callback**, which runs the loop at
**50 Hz** (`osTimerStart(…, 20U)`), after a 500 ms start-up delay to let the estimator settle:

```
observer_timer_callback():
  update_speed()                       # wheel speed from encoder delta
  get_phi(encoderA) → phi              # wheel angle
  IMU_read(); yi = [acc_angleY, gyroY] # measurements
  update_SSKF(yi)                      # steady-state Kalman update → theta, theta_dot
  get_xhat_vel(state)                  # assemble estimated state
  ctrl_set_x1/x2/x3(state); ctrl_update()
  u = getControl()
  if (ctrl_active) motor_apply_speed(u)
```

- **Observer (`observer.c`).** `update_SSKF` implements a **steady-state Kalman filter**
  `xhat = Ak·xhat + Kb·yi` with the gain matrices `Ak`/`Kb` **hard-coded** from the MATLAB
  design in §3.2. It fuses the accelerometer angle and gyro rate into the tilt estimate.
  `update_speed` converts encoder counts (1974 counts/rev) to wheel angular velocity.
- **Controller (`controller.c`).** *As submitted this module is a hand-tuned **PID** on the
  tilt angle (setpoint = upright), with integral anti-windup, output saturation and a
  dead-band* — note the `ctrl_set_x1/x2/x3` state-feedback hooks and the `getControl`/
  `getIntegrator` interface are shaped for the LQR-with-integrator design, so the PID is
  effectively a drop-in standing in for the LQR gain `K` at the same interface.
- **Actuation (`motor.c`).** `motor_apply_speed(omega)` turns a desired wheel velocity into
  a motor voltage via `Vin = Ra·Ia + Kw·omega` (the identified electrical model), then into
  a PWM duty cycle scaled by the measured battery voltage. Two H-bridge channels per motor
  are driven complementarily around a 127/255 mid-point.

### 4.4 Serial command interface (`cmd_parser.c`)

On boot the firmware presents a command shell over the Virtual COM port. Commands are
dispatched from a table; `help` prints them and an ASCII Nucleo pinout. Key commands:

| Command | Purpose |
|---------|---------|
| `help`, `reset` | Show help / reset the MCU |
| `heartbeat [start\|stop]` | Control the heartbeat LED task |
| `setVoltage [V]`, `setVelocity [w]` | Drive motors by voltage or velocity |
| `getVelocity`, `getRotation`, `getTorque [V]` | Read wheel speed / rotation / rig torque |
| `getXhat` | Print the observer's estimated state |
| `getControl [x1] [x2] [x3]` | Run one controller step for a given state — **the PIL hook** used by `run_balancingRobot_sim_PIL.m` |
| `getLog`, `IMU_Log`, `MOTOR_Log` | Stream logged data to serial (consumed by the MATLAB capture scripts) |
| `getMotorData [V]`, `getIMUData`, `getADC` | One-shot sensor dumps |

---

## 5. Typical workflow

1. **Model** the robot symbolically (`classBalancingRobot*`, `Linearise_velocity_system`).
2. **Identify** real parameters from hardware captures
   (`Sys_ID_get_motor_params` → `motorSysID_electrical`, `SysID_chassis`,
   `KF_ID_get_IMU_data` → `gyroCalcMeanVar` → `KalmanFilter`).
3. **Design** the LQR + steady-state Kalman gains in MATLAB.
4. **Simulate** the closed loop (`run_balancingRobot_sim`).
5. **Flash** the firmware (`make program`) with the Kalman/controller gains baked in.
6. **Validate** firmware control against the model over serial (`run_balancingRobot_sim_PIL`).
7. **Deploy** — the on-board observer + controller balance the robot live.

---

## 6. The build toolchain — what it is, and does it run on Linux?

### 6.1 Which files *are* the toolchain / build system

The firmware is built with **GNU Make driving the GNU Arm Embedded (`arm-none-eabi-gcc`)
cross-compiler**, and flashed with **OpenOCD** over the Nucleo's on-board ST-Link. The
build-related files in
[`stm32code_3429469/`](MCHA3500_project_3429469_BenjaminEwin/stm32code_3429469/) are:

- `makefile` — the entire build definition (compiler flags, source lists, targets `all` /
  `program` / `clean`).
- `STM32F446RETx_FLASH.ld` — the **linker script** (memory map). *Recovered* from the course
  `lab3_template` (see below).
- `RTE/` — `_Target_1/port.c`, `RTOS/FreeRTOSConfig.h`, `_Target_1/RTE_Components.h`,
  `Device/ARMCM4_FP/…` (FreeRTOS config & Cortex-M4 port). *Recovered* from `lab3_template`.

**External dependencies — now downloaded.** The makefile also expects an external library
workspace and the IMU driver, referenced by relative path. These lived in the separate
course-distributed **"MCHA Toolchain (Windows)"** bundle and did not come across in the move
to Linux. They have now been fetched from upstream and vendored into [`libraries/`](libraries/)
and [`stm32code_3429469/TM_MPU6050/`](MCHA3500_project_3429469_BenjaminEwin/stm32code_3429469/TM_MPU6050/):

| makefile variable | path | source (version) |
|---|---|---|
| `STM32CUBE_ROOT` | `../../libraries/STM32Cube_F4_FW` | [STM32CubeF4](https://github.com/STMicroelectronics/STM32CubeF4) **v1.28.0** (HAL + CMSIS DSP headers + F446 device headers) |
| `CMSIS_ROOT` | `../../libraries/CMSIS_5` | [CMSIS_5](https://github.com/ARM-software/CMSIS_5) **5.3.0** (core/RTOS2 headers) |
| `RTOS_ROOT` | `../../libraries/CMSIS-FreeRTOS` | [CMSIS-FreeRTOS](https://github.com/ARM-software/CMSIS-FreeRTOS) **v10.0.1** (matches the recovered `port.c`) |
| `UNITY_ROOT` | `../../libraries/Unity` | [Unity](https://github.com/ThrowTheSwitch/Unity) **v2.5.2** (host tests only; not built here) |
| `MPU6050LIB` | `TM_MPU6050` | [Tilen Majerle's STM32Fxxx HAL libraries](https://github.com/MaJerle/stm32fxxx-hal-libraries) (MPU-6050 + I2C/GPIO/RCC) |

`STM32Cube_F4_FW/` is trimmed to just the `Drivers/` subtrees the makefile compiles/links
(~40 MB instead of the full ~874 MB package); exact versions and commands to re-fetch any of
these dependencies — including the full CubeF4 tree — are in [`libraries/RESTORE.md`](libraries/RESTORE.md).

Every one of the makefile's 19 referenced library/firmware paths resolves, and **the
firmware now compiles cleanly** — verified on this machine with `arm-none-eabi-gcc`
**11.2.1** (an exact match to the course's original toolchain). `make` produces
`bin/robot.elf` (FLASH 22%, RAM ~79% of the STM32F446RE — the RAM figure now includes the
~24 KB of post-run log buffers added for bring-up) with 0 errors (benign warnings,
mostly missing-field-initializers / unused-parameters in the TM driver). **Notes on how the
dependency set was assembled:**

- **Versions.** CubeF4 **v1.28.0** (HAL), CMSIS **5.3.0**, CMSIS-FreeRTOS **v10.0.1** (pinned
  to match the recovered `RTE/_Target_1/port.c`), Unity **v2.5.2**. If you ever bump the HAL
  and hit a compile error, fall back to CubeF4 **v1.27.1**.
- **DSP library.** The firmware uses no CMSIS-DSP symbols, but the makefile still links
  `libarm_cortexM4lf_math.a`. v1.28.0 stopped shipping that prebuilt archive, so the single
  `.a` was taken from CubeF4 **v1.27.1** and dropped at
  `Drivers/CMSIS/Lib/GCC/libarm_cortexM4lf_math.a`.
- **MPU-6050 driver reconstructed.** The original course `TM_MPU6050/` is lost, so this is
  assembled from upstream: the three compiled sources (`tm_stm32_gpio/i2c/mpu6050.c`) plus
  their header closure (`stm32fxxx_hal.h`, `defines.h`, `attributes.h`, `tm_stm32_rcc.h`).
  One edit was required: `#define STM32F4xx` is enabled in `TM_MPU6050/stm32fxxx_hal.h`,
  because the makefile defines the *device* macro `STM32F446xx` but the TM wrapper selects
  the HAL *family* on `STM32F4xx`.
- **`-std=c99`.** The makefile keeps `-std=c99` active (its comment warns it "breaks on
  Linux"); in practice the firmware target built fine with it under GCC 11.2.1 + newlib-nano,
  so no change was needed. If a host-side test build ever trips over `fileno()`, drop it.

The complete, buildable reference layout can also be seen in the sibling course folder
`…/MCHA3400/Assignment 3/assignment3_template_basic/` (same toolchain; its makefile differs
only in referencing `../libraries` one level up).

### 6.2 Was it Windows-specific?

**It was built on Windows, but the toolchain itself is cross-platform.** Evidence that the
*original build* was Windows:

- The generated dependency files (`build/*.d` in the Assignment 3 template) hard-code paths
  like
  `c:\users\benam\…\mcha toolchain windows\toolchain\gcc-arm-none-eabi\…\11.2.1\…`
  — i.e. a course-distributed **“MCHA Toolchain (Windows)”** bundle containing
  **GNU Arm Embedded GCC 11.2.1** plus the `libraries/` workspace.
- A comment in `motor.c` points at `"MCHA3500 Windows Toolchain\workspace\STM32Cube_F4_FW\…"`.
- The MATLAB serial scripts use Windows COM-port names (`serialport('COM7', …)`,
  `serial('COM1', …)`).

But nothing in the design is inherently Windows-only:

- `arm-none-eabi-gcc`, GNU Make and OpenOCD all have first-class Linux builds.
- The makefile is already **OS-aware**: it branches on `ifeq ($(OS),Windows_NT)` and uses
  `mkdir -p` on non-Windows hosts.
- The author even annotated a Linux portability issue directly: the line
  `CFLAGS += -std=c99 #Breaks on Linux due to removal of fileno() function from stdio`
  (in the Assignment 3 makefile the equivalent line is **commented out** for exactly this
  reason). On Linux you may need to drop `-std=c99` (or use `-std=gnu99`) for the host-side
  `syscalls.c`/`newlib` glue to compile.

### 6.3 Suitability for *this* machine (Linux)

This is a Linux host (Linux Mint 22.3). Tool status:

| Tool | Status here |
|------|-------------|
| `make` | ✅ system (`/usr/bin/make`) |
| `arm-none-eabi-gcc` | ✅ installed — xPack **11.2.1**, user-local at `~/opt/xpack-arm-none-eabi-gcc-11.2.1-1.2/bin` |
| `openocd` | ✅ installed — xPack **0.12.0**, user-local at `~/opt/xpack-openocd-0.12.0-6/bin` |
| `st-flash` | ❌ not installed (OpenOCD is used to flash instead) |
| `matlab` / `octave` | ❌ not installed |

**The firmware builds here.** The GCC/OpenOCD toolchains were installed *user-local* (no
root) from [xPack](https://xpack.github.io/) prebuilt releases, unpacked under `~/opt/`.
`apt install gcc-arm-none-eabi openocd` would also work but needs sudo.

To build / flash:

```sh
# put the user-local toolchains on PATH (add to ~/.bashrc to make permanent)
export PATH="$HOME/opt/xpack-arm-none-eabi-gcc-11.2.1-1.2/bin:$HOME/opt/xpack-openocd-0.12.0-6/bin:$PATH"

cd MCHA3500_project_3429469_BenjaminEwin/stm32code_3429469
make            # compile → bin/robot.elf   (verified: 0 errors)
make program    # flash via OpenOCD + ST-Link (needs the Nucleo plugged in)
```

The library workspace (`libraries/`) and `TM_MPU6050/` driver are already present and wired
to the makefile's relative paths, so no further setup is needed.

For the MATLAB-side serial scripts, change the Windows port name
`serialport('COM7', …)` to the Linux device node (typically `/dev/ttyACM0`), and run them
in MATLAB (none is installed here; GNU Octave is unlikely to run the OOP class + toolbox
code unchanged).

---

## 7. Other files

- **`reports/mcha3500_report_template/`** — LaTeX report template (`UoNMCHA.cls`), Harvard
  bib style, figures, and a `Code/serialtest.m` snippet showing the basic MATLAB⇄STM32
  serial handshake. Build artefacts (`.aux`, `.bbl`, `.log`, …) are checked in.
- **`reports/*.docx`** — report drafts and the `ENGG3500 robot demo` brief.
- **`reports/*.jpg` / `reports/*.png`** — robot photos and oscilloscope / data-acquisition captures.
- **`matlab/motorSysID_electrical.asv`** — a MATLAB editor autosave backup (safe to delete).
- **`MCHA3500_project_3429469_BenjaminEwin/3429469_gitLog.txt`** — the project's commit
  history (useful for tracing how each subsystem was brought up: encoders, IMU, Kalman
  filter, controller, …).

---

## 8. Hardware bring-up — current state

> **Status (2026-12-22): the robot balances.** The latest firmware held it upright,
> hands off, for **250 s**, until it was tipped over on purpose. It rejected a push during
> that run and moved only about ±0.7 cm while balancing.
>
> This section describes the firmware **as it is now** and how to run and tune it. The
> step-by-step history is in [`BRINGUP_TIMELINE.md`](BRINGUP_TIMELINE.md): what each
> session found, what it changed, and what each balance attempt did. Constant-by-constant
> checks against MATLAB are in [`FIRMWARE_VERIFICATION.md`](FIRMWARE_VERIFICATION.md).
>
> Method used throughout: **verify the implementation before tuning**. Record every
> attempt to RAM, dump it after the fall, and **pair each trace with a phone video**.
> Hand contact looks like balancing in the trace.

### 8.1 What changed from the submitted firmware

| Area | Submitted | Now | Why |
|---|---|---|---|
| Loop rate | 50 Hz | **200 Hz** (`5U` timer, `CTRL_T 0.005`) | The KF and LQR were designed at T = 0.005 |
| IMU bus | I²C1 PB6/PB7, 400 kHz | **I²C3 PA8/PC9, 100 kHz**, `Mem_Read`, DLPF on, bus recovery | The PCB wires the IMU to I²C3. The IMU never returned real data before this |
| Tilt angle θ | `atan2(accX,accZ) − π/2` through the steady-state KF | **Complementary filter** (τ = 1 s) of gyro and `atan2(accZ,accX) + IMU_THETA_OFFSET` | The KF trusted the accelerometer with τ = 26 ms, so the robot's own acceleration corrupted θ |
| Tilt rate θ̇ | KF output × 2 | **gyro − frozen bias** | The KF bias state absorbed handling transients (0.1–0.25 rad/s offset) |
| Controller | placeholder PID on the wrong state | **Acceleration-input LQR** (§8.2) | The velocity-input LQR needs positive feedback on measured wheel speed, which ran away on the hardware |
| PWM | ~500 kHz, wrong duty scale | **10 kHz** (PSC 38, ARR 255), duty = V·127.5/Vbatt | The L298 cannot switch at 500 kHz |
| Motor model | `Vin = R_a·I_a + 5.057·ω` | **`1.38·ω` + 2.9 V friction feed-forward + wheel-speed PI** (`KP_V` 1.5, `KI_V` 15) | Measured V ≈ 1.38·ω + 2.9. The current-sensor term injected phantom volts |
| Encoders | `GPIO_NOPULL` | `GPIO_PULLUP`; wheel B repaired | Encoder B's line was open and floating |
| Battery sense | ADC ch 14 (PC4), scale 11 | **ADC ch 4 (PA4)**, (10k+3.8k)/3.8k + 0.4 V for D2, read once per tick and filtered; low-battery arm block and cutoff | PC4 is not connected to the divider (checked against the KiCad netlist). The floating pin read 19.6–22.9 V against a real 12.4 V, so the motors got about 0.58× the commanded volts, with about 8% gain noise (fixed 2026-12-23) |
| Telemetry | live `printf` | **RAM ring log, dumped after a fall** | Live serial garbles under drive and overruns the loop |

### 8.2 The controller now running

`controller.c` with `CTRL_ACCEL_INPUT 1`. The wheel speed is a **state**, and the
controller outputs a wheel **acceleration** that it integrates itself:

```
e   = φ − φref                              (moving target, below)
z  += T·e   unless busy or sliding          (clamped ±Z_MAX = 40)
a   = a_ref − (KA_PHI·e + KA_W·(wc − wref) + KA_TH·(θ − θref) + KA_THD·θ̇ + KA_Z·z)
wc += a·T,  clamped ±U_MAX (9 rad/s)
u   = wc  →  motor_apply_speed(u)  →  one PI loop per wheel + heading hold
```

**Moving target (2026-12-23, `MT_*`).** The position terms track a target (φref, wref)
rather than the fixed point φ = 0. The target slides with the robot so |e| ≤ 2 rad
(~7 cm), is held still while the robot is busy recovering (|θ̇| > 0.5 or
|wc − wref| > 4, held 0.5 s), and otherwise moves to `ctrl_goal` (0 = where the attempt
started) at ≤ 1.5 rad/s and ≤ 1.5 rad/s², with feed-forward a_ref and θref = c·a_ref/λ².
Without it, run 4-4 fell driving back from ~28 cm with the speed pinned at −9 rad/s.
Driving later means moving `ctrl_goal`. Sim: `analysis/moving_target_sim.py`.

**Per-wheel speed loops and heading hold (2026-12-23, `motor.c`).** Each wheel has its
own PI loop on its own encoder (wheel B used to be driven open-loop with wheel A's
voltage and ran 8–11% fast). The speed command is split ±d with
d = `HEAD_KP`·((φA − φB) − heading_ref), |d| ≤ `HEAD_DMAX`, so the robot holds its
heading. On its own, encoder heading cannot see tyre slip or a hand twist.

**Gyro heading hold (2026-12-23, `motor.c`, `HEAD_GYRO_*`).** The yaw gyro (gyro X, left
positive) gets its bias from the same still windows as the tilt gyro (`yaw_bias`). From
arming, ψ = ∫(gyroX − `yaw_bias`) dt, and a slow outer loop moves the encoder hold's
target: `heading_ref` += T·clamp(−K·(W/r)·ψ, ±`HEAD_GYRO_RMAX`), with r = 34.25 mm and
W = 230 mm. So ψ decays back to 0 with a time constant of about 1/K = 1 s. Run 4-8: a
34° twist was undone in about 2 s.

| Gain | Value (v2) | |
|---|---|---|
| `KA_PHI` | −2.724801 | wheel angle relative to the chassis (encoder A) |
| `KA_W` | −3.212271 | the controller's own commanded speed wc, not the measured speed |
| `KA_TH` | −674.112661 | tilt |
| `KA_THD` | −103.600294 | tilt rate |
| `KA_Z` | −1.0 | integral of wheel angle |

The design model is φ̇ = wc, ẇc = a, θ̈ = λ²θ − c·a, ż = φ, with Q = diag(1, 1, 1000, 1, 1)
and R = 1. It uses **measured** plant values: λ = 6.5 /s and c = M21/M22 = 0.18.
[`matlab/design_accel_input_LQR.m`](matlab/design_accel_input_LQR.m) reproduces these
gains and includes a robustness grid. In the linear model they stay stable for
c = 0.14–0.22 over λ = 5.5–8.5.

**Why not the original velocity-input LQR?** Its tilt-momentum state is
p_θ = M22·θ̇ + M21·ω. Written in measured signals, it feeds back the measured wheel speed
with a **positive** gain (+3.86·ω). On the robot that ran away to the speed limit within
15 ms, because of the encoder's 0.64 rad/s speed quantum, wheel slip and estimator lag.
The angle-only mode is structurally unstable (one real right-half-plane pole at
1.6–2.2 /s). Both laws are still in `controller.c`, under `#elif CTRL_USE_POSITION` and
`#else`.

**Model corrections found on the way** (details in §3 of the timeline):

- `SysID_chassis.m` fits the swing test about the **pivot**, so the identified Jc
  already contains mc·l². The model adds mc·l² again.
- The model's r = 0.0685 m is the wheel **diameter** (found 2026-12-23); r = 0.03425 m.
  With both fixes, M22 is 0.0305 (0.0538 as submitted).
- Free-fall with the wheels locked gave **λ ≈ 5.7–7.3 /s**. The model gives 4.47 as
  submitted, or 5.94 with both fixes.
- The hands-off coupling is **c ≈ 0.15–0.23**. The model gives 0.23 as submitted, or 0.165
  with both fixes.

The v1 gains, designed for c = 0.42, oscillated and fell.

### 8.3 Estimator

In `observer.c`, `update_SSKF()`:

- **θ̇ = gyro − `gyro_bias`.** The bias is learned only while the robot lies still after
  boot. It needs a 1 s window (`GB_WIN` 200 samples) with peak-to-peak below
  `GB_STILL_PP` 0.010 rad/s. Then it is frozen and `gyro_bias_valid` is set. The board
  prints `GYRO_BIAS … (ready to arm)` once. The usual value is −0.008 to −0.010 rad/s.
- **θ = complementary filter**, `CF_TAU` 1 s: θ ← a·(θ + θ̇·T) + (1 − a)·θ_acc.
- The original steady-state KF still runs. Its θ is logged as `theta_kf` for
  comparison, but it is not used.
- **`IMU_THETA_OFFSET` = −0.1791** (`IMU.c`). It was recalibrated after the IMU was glued
  down. Before that the IMU sat on flexible header pins with about 7° of play. The
  calibration repeats to 0.0003 rad. **If the IMU is remounted, recalibrate**: run
  `DIAG_TEST 1` with the chassis vertical and subtract the mean θ.

### 8.4 Gotchas (read before touching hardware)

- **Boot the robot lying flat and untouched.** The gyro bias is learned then, and the
  robot will not arm until it has a bias. Stand it up afterwards.
- **Arming gate.** The motors stay off until |θ| < 0.05 rad and |θ̇| < 0.30 rad/s for
  0.3 s. At arming the firmware resets the encoder, the speed differencer, the controller
  state and the PI integrator, so the release point becomes the position reference.
  Hold it upright and still; it then starts driving by itself.
- **Fall cutoff** at |θ| > 0.6 rad: the motors go to 0 V and the log is dumped.
- **Latched I²C bus means a dead boot.** The board is silent and the CPU sits in
  `I2C_WaitOnFlagUntilTimeout`. Bus recovery now runs at boot. If it still happens,
  **power-cycle the PCB**; an SWD reset does not clear it.
- **No live `printf` in the control path.** It garbles under motor drive, and at 200 Hz a
  blocking print overruns the loop.
- **Wait for the operator.** Do not start a capture, reset or flash while someone is
  setting the robot up unless they have said they are ready. Never ask for a physical
  action and take the reading in the same step.

### 8.5 Build, flash, serial

```bash
export PATH="$HOME/opt/xpack-arm-none-eabi-gcc-11.2.1-1.2/bin:$HOME/opt/xpack-openocd-0.12.0-6/bin:$PATH"  # already in ~/.bashrc
cd "MCHA3500_project_3429469_BenjaminEwin/stm32code_3429469"
make && make program                          # build + flash (verify, reset)

stty -F /dev/ttyACM0 115200 raw -echo
timeout 600 cat /dev/ttyACM0 > trace.txt      # capture (start BEFORE the attempt)

openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "init; reset run; exit"    # SWD reset
openocd -f interface/stlink.cfg -f target/stm32f4x.cfg -c "init; halt; reg pc; exit" # where is the CPU?
```

Send `\r\n` before a serial command. A garbage prefix once produced
`Unknown command …reset`. If SWD reads a target voltage of about 0.1 V, the PCB is off.

### 8.6 Running a balance attempt and reading the log

1. Boot or flash with the robot **lying still**, and wait for `GYRO_BIAS … (ready to arm)`.
2. Start the serial capture.
3. Stand it up, hold it still at vertical until the wheels start working, then let go.
   Video it.
4. It keeps balancing indefinitely (`LOG_RING`). When it falls or is tipped over, it
   dumps the last 1000 samples (5 s):

   ```
   LOG_BEGIN rate=200 n=1000 total=<samples since arming> balanced_s=<s> diag=0 cols=i,theta,thetadot,ucmd,phi,wmeasA,wmeasB,acc,gyro,theta_kf,psi,psienc gbias=<rad/s>
   <i> <θ> <θ̇> <u=wc> <φ> <ωA> <ωB> <θ_acc> <gyro> <θ_kf> <ψ gyro> <ψ encoders>
   LOG_END
   ```

   `i` is the absolute sample index, so time is i/200 s. ωB is sign-corrected (same sign
   as ωA) from the 2026-12-23 build on; in older logs it is mirror-signed.
   The log is stored as scaled int16 in RAM (lossless for φ and ω, 1–2·10⁻⁴ for the
   rest), and the printed format is unchanged.
5. Save the capture in [`logs/`](logs/) with a descriptive name, and add a row to its index.
   Earlier traces there are baselines, e.g. the 250 s run for the limit cycle.
6. If the serial dump is lost, the log arrays are still in RAM and can be read over SWD
   (`mdw` on the `_log_*` symbols; addresses from `arm-none-eabi-nm bin/robot.elf`).

### 8.7 Test modes (`observer_task.c`, set one to non-zero, rebuild, flash)

| Switch | Robot position | What it does |
|---|---|---|
| `DIAG_TEST 1` | propped vertical, motors off | 10 s stationary log at 100 Hz: estimator noise, IMU offset calibration |
| `DIAG_TEST 2` | held upright on fingertips | ±1.5 V buzz as a release cue, then a ±20 rad/s² wheel-acceleration ramp at 0.25–0.55 s: free-fall λ and coupling c. Keep hands completely off after the buzz |
| `MOTOR_CHAR_TEST 1` | wheels off the ground | open-loop 0/4/8/12 V staircase: motor V–ω curve |
| `VEL_STEP_TEST 1` | wheels off the ground | 0/1/3/5/−3 rad/s staircase through the PI loop: speed tracking of both wheels |

`DIAG_TEST` modes run once per boot. Set every switch back to `0` for balancing.

### 8.8 Tuning knobs

| File | Symbol | Meaning |
|---|---|---|
| `controller.c` | `CTRL_ACCEL_INPUT` | `1` = acceleration-input LQR (current). `0` selects the older laws via `CTRL_USE_POSITION` |
| `controller.c` | `KA_PHI, KA_W, KA_TH, KA_THD, KA_Z` | acceleration-input gains. Redesign with `matlab/design_accel_input_LQR.m` |
| `controller.c` | `U_MAX, Z_MAX, FALL_LIMIT, U_SIGN` | wc clamp (**9** rad/s) / integrator clamp (**40**) / fall cutoff (0.6 rad) / drive sign (+1) |
| `controller.c` | `MT_E_MAX, MT_V_REF, MT_A_REF, MT_THD_BUSY, MT_W_BUSY, MT_HOLD` | moving target: 2 rad / 1.5 rad/s / 1.5 rad/s² / 0.5 rad/s / 4 rad/s / 0.5 s |
| `motor.c` | `HEAD_KP, HEAD_DMAX` | heading hold: 2 (rad/s per rad of A−B) / ±1 rad/s split |
| `motor.c` | `HEAD_GYRO_ENABLE, HEAD_GYRO_SIGN, HEAD_GYRO_K, HEAD_GYRO_RMAX, WHEEL_R, TRACK_W` | gyro heading: on / +1 (roll test) / 1 /s / 1.5 wheel-rad/s of A−B (13°/s yaw) / 0.03425 m / 0.230 m |
| `observer.c` | `CF_TAU`, `GB_WIN`, `GB_STILL_PP` | complementary-filter time constant / bias window / stillness threshold |
| `IMU.c` | `IMU_THETA_OFFSET` | upright offset (−0.1301 since 2026-12-23; was −0.1791) |
| `motor.c` | `K_w, V_FRICTION, KP_V, KI_V, VEL_LOOP_ENABLE` | feed-forward **0.848 V·s/rad** and friction **1.87 V**, measured in real volts 2026-12-23 (V = 0.848·ω + 1.87, residual 0.03 V; 12.0 rad/s at 12 V unloaded). The PI gains are the old 1.5 / 15 × `VOLT_SCALE_2026_12_23` (12.38/21.2) = 0.876 / 8.76 |
| `motor.c` | `BATT_ARM_MIN, BATT_CUTOFF, BATT_V_D2` | 10.5 V (3.5 V/cell) arm block, 9.9 V (3.3 V/cell, 2 s filter) latched cutoff, D2 drop 0.4 V (unmeasured) |
| `observer_task.c` | `LOG_START_TH, ARM_RATE_TH, ARM_HOLD_N, LOG_N, LOG_RING` | arming gate / log length / ring mode |

### 8.9 What's left (to-do list, as of 2026-12-22)

The robot balances, so what remains is refinement. The list is in priority order, and
each group's items are roughly in order too. Change one thing per run and keep each
trace in [`logs/`](logs/). Every firmware change means a flash and a hardware run, so
follow the protocol in §8.6.

#### 1. Calm the limit cycle (highest value)

- **Symptom:** a steady sway with a period of about 0.65–0.7 s:
  - θ from −0.007 to +0.026 rad;
  - φ ±0.2 rad (about ±0.7 cm of wheel travel);
  - commanded speed u between −2.7 and +2.8 rad/s.
- **Analysis (2026-12-23, offline):** [`analysis/limit_cycle_backlash.py`](analysis/limit_cycle_backlash.py)
  reproduces all of this from the baseline trace.
  - The firmware law matches the trace exactly, and the actuator is fast (τ ≈ 10 ms plus
    one sample). Wheel A reads 0 in 17% of samples, but that is encoder quantization at
    |u| < 0.64 rad/s: it never reads 0 while |u| > 1.
  - At the cycle frequency, the plant gives **0.56× the model's tilt-per-wheel-speed, with
    26° of extra lag**.
  - A 200 Hz nonlinear simulation with quantization, the PI loop, friction and stiction
    stays calm (u within ±0.4 rad/s). Adding **gearbox backlash** of half-width 0.03–0.08 rad
    at the wheel reproduces the gain, phase, period and (at about 0.08 rad) the amplitude.
  - **So the friction feed-forward is probably not the cause.** On the backlash model,
    fading `V_FRICTION` or lowering it makes the cycle *larger*, and gentler LQR weights
    barely change it.
- **Backlash measured (2026-12-23):** wheel A has about 3 mm of free play at the tread
  (0.044 rad). The encoder saw only 2 counts (0.006 rad) of it, so about 0.038 rad is hidden
  (b ≈ 0.019 rad half-width). In the model this gives the right gain, phase and period, but
  only about ⅕ of the amplitude. Backlash is part of the cause; something else (tyre or shaft
  compliance, wheel B, or more play under load) amplifies it.
- **Run 2026-12-23 after the battery fix** (`logs/2026-12-23_1411_…_71s.txt`): balanced
  71 s until it was **tipped over by hand** (the θ̇ steps of +0.5 and +1.04 rad/s at 70.5 and
  70.9 s are the push, not a backlash clunk, which was a first misreading). The limit cycle
  is the same as before (θ p-p 0.033, 0.65 s), so the volt rescaling is about right. In the
  model, `U_MAX` 6 survives θ̇ kicks up to 0.75 rad/s, 8 → 1.05 and 10 → 1.3, so raising it
  should help push recovery (§8.9 item 2).
- **Run 2026-12-23 with the measured `K_w`/`V_FRICTION`** (`logs/2026-12-23_1439_accelLQR-v2_measKw_62s.txt`):
  62 s until tipped by hand. The cycle is about the same (θ p-p 0.027, 0.69 s).
- **The balance-point tilt is drifting:** the mean θ while balancing was +0.008 (12-22),
  then +0.024 and +0.049 rad (12-23 runs 1 and 2). In run 2 the ∫φ integrator sat at its
  ±20 clamp and the robot held station ~16 cm from its start. The IMU is still firmly glued;
  the battery had been removed and refitted (it is held by friction), so the centre of mass
  moved. **Fixed by re-trimming** `IMU_THETA_OFFSET` −0.1791 → −0.1301: the next run
  (`logs/2026-12-23_1602_accelLQR-v2_imuTrim_207s.txt`) balanced 207 s until tipped by hand,
  mean θ +0.006, φ within ±0.3 rad of its start, ∫φ ≈ −3 (well off the clamp). The sway was
  unchanged (θ p-p 0.028, 0.67 s), as expected. Mark the battery position so it is refitted
  in the same place.
- **How the backlash was measured:** With the motors off, hold the chassis and rock
  one wheel gently between the ends of its free play, reading `getRotation` at each end
  (now fixed). Feel or measure the play at the tyre. If the wheel moves but the count
  does not, the encoder is on the motor side of the gearbox and the hypothesis holds.
- **Then: backlash inversion in firmware.** On each reversal of wc, command an extra 2·b of
  motor travel (at up to about 6 rad/s) to cross the dead zone. In the model, with b
  correct, this cuts the sway about 5× (θ p-p 0.027 → 0.005). Underestimating b still
  helps; overestimating it by 25% or more makes things worse, so start from the measured
  value or lower.
- **Measure:** compare the amplitude and period against the baseline
  `logs/2026-12-22_1655_accelLQR-v2_ring_250s.txt` (first 590 rows; the push is at 248.36 s).
- **Mean lean** of about +0.005 rad: trim `IMU_THETA_OFFSET` (re-run `DIAG_TEST 1`), or
  leave it to the ∫φ term.

#### 2. Robustness checks (not yet done)

- **Surfaces:** all tests so far were on one surface. Try a hard floor, carpet and a
  slight slope.
- **Pushes:** partly done 2026-12-23. `U_MAX` raised 6 → 9 rad/s; pushes up to
  θ̇ ≈ 1.3 rad/s recover (the sim puts the limit about there, set by `U_MAX`). Bigger
  pushes need more wheel speed, not a different position loop.
- **Battery:** test at low battery. The duty cycle compensates for battery voltage, but
  `K_w` and `V_FRICTION` were measured at a single voltage.
- ~~**Add a low-battery cutoff.**~~ **Done 2026-12-23** (3S 11.1 V 5000 mAh LiPo). The firmware
  will not arm below 10.5 V. Below 9.9 V (2 s filter) the drive stops, latched until reboot,
  and the log is dumped. Boot prints `battery … V`, and the log header has `batt=`.
  Fixing this found the battery-sense bug (§8.1). Still to do: measure D2's drop
  (TP3 − TP5) and set `BATT_V_D2`.
- ~~**Re-measure the motor in real volts.**~~ **Done 2026-12-23**
  (`logs/2026-12-23_1433_motorchar_realvolts.txt`): V = 0.848·ω + 1.87 V, no hysteresis,
  breakaway between 2 and 3 V, and 12.0 rad/s at 12 V unloaded. Set in `motor.c`.
  `VEL_STEP_TEST` re-run with per-wheel loops (`logs/2026-12-23_1701_velstep_perwheel_heading.txt`):
  both wheels track 1–8 rad/s within 1%. `U_MAX` raised to 9.
- ~~**IMU init can hang at boot.**~~ **Fixed 2026-12-23:** `IMU_init()` ran before the
  scheduler, where the HAL tick does not advance, so a missed I²C ACK hung forever. It now
  runs at the start of the observer thread and retries, printing `IMU not responding`.

#### 3. Firmware housekeeping

- ~~**RAM is at 88.7%**~~ **Done 2026-12-23:** the log is stored as scaled int16, so RAM
  is now 74.9% (18 kB freed). The dump format is unchanged. In use since 2026-12-23.
- **Inactive code:** the velocity-input and angle-only laws, the steady-state KF (still
  runs every tick, logged only), and four test modes are all compiled in. Either remove
  them or keep them behind their switches and say so here.
- **Small known bugs (fixed and flashed 2026-12-23):**
  - `getRotation` printed `int32_t` counts with `%f`. It now prints counts and wheel
    angles (raw, so B is still mirror-signed there);
  - `wmeasB` was mirror-signed. `observer_speed_B` now carries `ENC_B_SIGN` (−1), so it
    has the same sign as wheel A.

#### 4. MATLAB and the model

- ~~**Run `design_accel_input_LQR.m`**~~ **Done 2026-12-23** (MATLAB R2025a at
  `/usr/local/MATLAB/R2025a/bin/matlab -batch`): it reproduces the firmware gains and
  poles exactly; discrete max |z| = 0.9965.
- **Update `run_balancingRobot_sim.m` and `run_balancingRobot_sim_PIL.m`.** They still
  simulate the original velocity-input LQR and the KF. Change them to the
  acceleration-input LQR and the complementary filter, so the simulation matches the robot.
- **Reconcile the model with the hardware.** The model's λ and c were about 30% off.
  Found 2026-12-23: **r = 0.0685 m in the model is the wheel diameter, not the radius.**
  The wheels are 68.5 mm across, so r = 0.03425 m. With that, and with Jc's double count
  fixed (§8.2), the model gives λ = 5.94 /s and c = 0.165, against the measured 6.5 and
  0.18, where r = 0.0685 gave 5.07 and 0.301. The firmware gains use the measured λ and c,
  so balancing is unaffected. The MATLAB scripts in `matlab/` now use r = 0.03425 m and the
  centre-of-mass Jc (`design_accel_input_LQR.m`, `run_balancingRobot_sim*.m`,
  `classBalancingRobotFlow.m`; the submitted copy in `simulation_3429469/` is left as it
  was). Distances in these
  docs written before then used r ≈ 0.07 m and were about 2× too large; they have been
  halved.

#### 5. Features (optional)

- **Yaw control. Done 2026-12-23:** encoder heading hold, with a gyro heading loop on
  top (§8.2). Run 4-8 (`logs/2026-12-23_2340_accelLQR-v2_gyroheading_twist_16s.txt`):
  twisted 34° right by hand (ψ −0.60 rad; the tyres slid, so the encoder yaw moved only
  +0.08). After release, it turned back to ψ −0.03 within 2 s and −0.01 at 2.8 s. The
  wheels made the correction: the encoder yaw went +0.08 → +0.56. Before the twist,
  ψ drifted only 0.002 rad in 11 s. Turning later = moving the ψ target (not built yet:
  add a `head_psi_ref` and drive it over serial). The notes below are the record of how
  it was built.
  - **Axis check done** (`logs/2026-12-23_1723_gyroaxis_handturn.txt`, `GYRO_AXIS_TEST`).
    Upright, gravity is along +X, so **yaw is gyro X** (not Z). Turning left
    (anticlockwise seen from above) is **positive**: hand turns integrated to +1.57 rad
    for 90° left and −1.66 for ~95° right. Gyro Z and Y stay quiet during a turn. Bias
    at rest −0.0139 rad/s; after removing it the integral drifts < 0.001 rad in 14 s.
  - **Measured:** wheel diameter 68.5 mm (r = 0.03425 m) and track width 230 mm
    (tyre centre to tyre centre). Roll test (`logs/2026-12-23_2330_gyroaxis_roll_encyaw.txt`,
    motors off, rolled 90° left and right by hand): the encoder yaw has the same sign as the
    gyro (`HEAD_GYRO_SIGN` +1) but reads 0.88–0.91× as much. So the effective track is
    about 207 mm, or the tyres scrub; it only changes the loop gain by about 10%. The yaw
    bias also warms up after power-on (−0.019 → −0.013 rad/s over minutes), which is why
    it is re-learnt whenever the robot lies still. They convert
    heading to wheel-angle difference: ψ = r·(φA − φB)/track, so
    Δφ = ψ·track/r. Check the sign of (φA − φB) against +ψ (left) when building it.
  - **Plan:**
    1. Yaw-gyro bias at boot, measured with the robot still, the same way as the tilt
       gyro (`gyro_bias_update`). Freeze it while balancing.
    2. Integrate ψ = ∫(gyroX − bias) dt every tick from arming; ψref = 0 at arming.
    3. Keep the encoder heading hold as the fast loop. Move its target slowly so the
       gyro heading returns to ψref: `heading_ref` += T·k·(ψref − ψ)·track/r, with
       k ≈ 1 /s and a rate limit, so a slipped twist is undone over about a second.
       (Or replace the encoder error with the gyro error outright; the blend keeps the
       encoder's smoothness and quantisation-free fast response.)
    4. Turning later = moving ψref, in real radians.
  - **Test:** a balance run with a forced twist; it should turn back fully to its start
    heading. The planned wheels-off test was skipped: the balance build arms whenever it
    is held upright, so it would spin the wheels in the air. The roll test checked the sign
    instead.
  - Side finding from the same test: accel Z reads −11.1 / +8.4 m/s² on opposite faces,
    an offset of about −1.35 m/s². At upright that alone tilts the computed angle by
    about −0.13 rad, so most of `IMU_THETA_OFFSET` (−0.1301) is accelerometer bias, not
    mounting. Equivalent near upright, so no change is needed.
- **Driving.** The moving target is the structure for it: set `ctrl_goal` (or the target
  speed) over serial. Sim: 25 cm (7.2 rad) moves at 5–17 cm/s with ≤ 2 cm overshoot.

#### 6. Documentation and repo

- **Fold §8 into §3–§4.** §3–§4 still describe the submitted design and firmware, so the
  README currently reads as "original plus amendments".
- **CI build (optional):** a GitHub Actions job running `make` with xPack GCC 11.2.1 on
  each push.
- **Videos are not in git** (`.gitignore`). Store them somewhere stable with the same
  timestamps as the `logs/` files, so traces and videos can still be paired.

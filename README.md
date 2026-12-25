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
> **Update (2026-12-23):** it now recovers from pushes up to θ̇ ≈ 1.3 rad/s and rolls back
> to where it started (moving target). With per-wheel speed loops and gyro heading hold, it
> also turns back to its starting heading after being twisted. Open work is in §8.9.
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
z  += T·e   unless busy                     (clamped ±Z_MAX = 40)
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
Since drive test 5-3 (2026-12-24), z also integrates while the target is sliding (it used
to freeze then, so a lean offset bigger than the position term could pin the robot 2 rad
from its target with z unable to help). A push still freezes z through the busy hold.
φ is the mean of the two wheel encoders (it was wheel A alone, so a spin read as travel).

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

**Drive layer (2026-12-24, `drive.c`, `pico_link.c`; floor tests 5-1 to 5-12 and two
joystick-style tests: it drives, with a lean feed-forward, since a loose wheel screw was
found on 2026-12-25; see §8.9 item 3).** Speed
and turn-rate commands, from either the ST-Link serial console or a Raspberry Pi Pico W
on USART1. The last command wins. The protocol is the same text on both links:

| Command | Reply | Effect |
|---|---|---|
| `drive <v> <turn>` | `ok` | v forward (m/s, ≤ 0.10), turn = yaw rate (rad/s, left +, ≤ 0.8). Lasts 0.5 s: repeat it, or the robot stops |
| `stop` | `ok` | same as `drive 0 0` |
| `status` | `status bal= drv= v= turn= src= x= psi= batt= phi= pref= wref= z= busy= wc=` | x = wheel travel since arming (m), psi = gyro heading (rad); then the controller's φ, target φref/wref, integrator z, busy hold (s) and wheel-speed command wc |
| `ping` (Pico link only) | `pong` | link check |
| `leanff [deg]` (serial only) | `leanff <deg> deg` | get or set the drive lean feed-forward (default 0.8, 0 = off, ≤ 3.4°); not kept across a reset |

- **When commands apply:** drive commands are ignored unless the robot is balancing, and
  for 1 s after it arms, so a command stream already running cannot drive it off the
  moment it is released.
- **Speed:** the commanded speed becomes the moving target's desired speed (speed mode in
  `controller.c`). Acceleration is still limited to `MT_A_REF`, and the target is held at 0
  while the robot recovers from a push. When the command ends, `ctrl_goal` is set to where
  the target can stop, so the robot does not roll back to its start.
- **Lean feed-forward (2026-12-25):** the tilt reference gets `ctrl_th_ff` (default 0.8°)
  in the direction the target moves, ramped in over |wref| < 0.5 rad/s. Without it the
  drive command could ask for only ~0.85° of lean (5.45 from the capped position error
  plus ~4.7 from the speed error, / 674 per rad), less than it takes to break the robot
  free, so it sat 2 rad behind the target until z wound up over seconds.
- **Turning:** the heading target ψref moves at the commanded rate (ramped at 2 rad/s²).
  `heading_ref` and the wheel-speed split get a feed-forward using the effective track,
  0.207 m (0.9 × 230 mm, from the roll test). The gyro loop then corrects ψ to ψref.
- **Why 0.10 m/s:** [`analysis/drive_sim.py`](analysis/drive_sim.py) shows that cruising
  costs push margin against a push from behind. From rest the robot survives 0.67 × run
  4-4's push 3; at 3 rad/s (~0.10 m/s) that falls to 0.45, at 4.5 rad/s to 0.35, and at
  6 rad/s to 0.24.
- **Pico link:** USART1 at 38400 8N1. STM32 PA9 (TX, Nucleo CN10-21) goes to Pico GP10,
  and PA10 (RX, CN10-33) to Pico GP11 (PCB nets GPIO10/GPIO11). GP10/11 are not RP2040
  UART TX/RX pins, so the Pico runs a PIO UART: [`pico/robot_link.py`](pico/robot_link.py).
  An example drive script is in [`pico/main.py`](pico/main.py).
  **Bluetooth remote (2026-12-25/26: bench test passed; two floor drives):** two Pico Ws over BLE.
  [`pico/robot_ble.py`](pico/robot_ble.py) on the robot (BLE peripheral → `RobotLink`,
  stops after 0.3 s without a command or on disconnect) and [`pico/remote.py`](pico/remote.py)
  in the hand-held one (four buttons or an analog stick → a command at 20 Hz), sharing
  [`pico/ble_proto.py`](pico/ble_proto.py). Each file's header lists what to copy where;
  both need `aioble` (`mpremote mip install aioble`).

  **Remote wiring (dual-potentiometer joystick module, e.g. KY-023; `INPUT = "joystick"`):**

  | Joystick pin | Pico W pin | Pico W GPIO | Notes |
  |---|---|---|---|
  | GND | 33 (AGND) | — | analog ground: least ADC noise (any GND pin works) |
  | +5V / VCC | 36 (3V3(OUT)) | — | **3.3 V, not 5 V**: the ADC reads 0–3.3 V |
  | VRx | 31 | GP26 / ADC0 | left–right → turn |
  | VRy | 32 | GP27 / ADC1 | forward–back → speed |
  | SW | 29 | GP22 | stick pushed in = stop (internal pull-up) |
  | — (push button) | 20 and 18 (GND) | GP15 | separate stop button, optional |
  | — (battery) | 39 (VSYS) and 38 (GND) | — | 1.8–5.5 V: a 1S LiPo, 3×AA/AAA, or a USB power bank on the micro-USB instead |

  Keep the stick centred while the remote powers up (that sets the zero). On this
  module VRx moves with forward–back, so `SWAP_XY = True`; if a direction comes out
  reversed after that, set `INVERT_Y` / `INVERT_X` in `remote.py`. Full stick is
  0.08 m/s and 0.6 rad/s (`V_CMD`, `TURN_CMD`). After a restart the remote takes up to
  ~10 s to reconnect.

  **Bench test (2026-12-25, robot lying flat, read from the STM32's `status`, which shows
  the last command even when not balancing):** centred 0 / 0; full forward v +0.079;
  full left turn +0.59; pressed in 0 / 0; full forward + pressed 0 / 0 (the stop wins);
  remote unplugged while held forward → the robot Pico sent `stop` (v 0). Bugs found and
  fixed on the way:
  - **STM32 HardFault on the first `status` over the Pico link:** the Pico-link thread's
    1 kB stack overflowed (`snprintf` of 14 floats) into its own RX queue, and the next
    received byte faulted in `xQueueReceive` (read over SWD: precise bus fault,
    BFAR 0x40008000). `pico_link.c` and `cmd_task.c` stacks are now 2 kB; the status
    buffer is static.
  - **The Pico's PIO receiver drops a byte in ~3% of status lines** (150 characters at
    38400). `RobotLink.status()` accepts a line only if all 14 fields parse;
    `read_line` drops non-ASCII bytes (MicroPython's `decode` ignores `errors=`).
  - **One bad status line stopped the whole robot program** while BLE stayed connected,
    so commands went nowhere. Every loop in `robot_ble.py` now catches and prints its
    own errors.
  - Status notifications never arrived (the same dead program); the remote reads the
    status value every 0.5 s instead.
  - Both Picos had an existing `main.py`; each is kept on its Pico as `main_old.py`.
  - **Floor drive 1 (90 s):** handled and responded well, but turned right whenever the
    stick was centred: the remote sent turn −0.07 rad/s. The remote had taken its zero
    at power-up while the stick was being touched (~6000 counts off on GP27). Now a
    power-up zero more than `CENTRE_TOL` (3000) from `CENTRE_DEFAULT` (this stick's
    resting reading) is refused, and holding the stick pressed in for 2 s re-zeroes it.
  - **Floor drive 2 (76 s):** centred stick sent exactly 0 / 0; standing 31 s the heading
    held within 0.004 rad and the position within 1 cm; drove −26…+20 cm and turned up to
    85° both ways at ±0.6 rad/s. After a turn the heading settles ~4–5° back over ~2 s
    (the gyro loop reaching ψref), then holds.
  - Captures for these runs: [`tools/capture_poll.py`](tools/capture_poll.py) (keeps the
    port open and polls `status` at 2 Hz; a `cat` plus separate `printf` writes ended
    when a writer closed the port).
  - **USB power:** the VSYS–TP6 wire has no diode. With the robot Pico's USB plugged in,
    keep the robot battery on; unplug the USB before switching the battery off. The Pico link ignores
  unknown lines without replying, so a loopback or a floating line cannot start an echo
  loop.

| Gain | Value (v2) | |
|---|---|---|
| `KA_PHI` | −2.724801 | wheel angle relative to the chassis (mean of encoders A and B) |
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
   LOG_BEGIN rate=200 n=1000 total=<samples logged> balanced_s=<s> diag=0 cols=i,theta,thetadot,ucmd,phi,wmeasA,wmeasB,acc,gyro,theta_kf,psi,psienc,blpaid,pref,wref,z gbias=<rad/s> batt=<V> frozen=<0|1> end_s=<s>
   <i> <θ> <θ̇> <u=wc+backlash extra> <φ> <ωA> <ωB> <θ_acc> <gyro> <θ_kf> <ψ gyro> <ψ encoders> <backlash travel> <φref> <wref> <z>
   LOG_END
   ```

   **Drive freeze (2026-12-25):** once a drive command has ended, the log records 1 s
   more (`LOG_FREEZE_N`) and then stops writing, so the dump holds the drive however
   late the tip; `frozen=1`, and `end_s` is the real time of the tip. One freeze per
   arming. The dump of 1000 lines takes ~10 s: wait for `LOG_END` before stopping the
   capture.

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
| `HOLD_V_TEST 1` | wheels off the ground | holds the voltage from `setVoltage V` on both motors (0 V at boot), prints both wheel speeds and encoder counts at 2 Hz; cuts out 60 s after the last `setVoltage`. For probing the motor wiring with a meter. 4 V gives about 2.5 rad/s |

`DIAG_TEST` modes run once per boot. Set every switch back to `0` for balancing.

### 8.8 Tuning knobs

| File | Symbol | Meaning |
|---|---|---|
| `controller.c` | `CTRL_ACCEL_INPUT` | `1` = acceleration-input LQR (current). `0` selects the older laws via `CTRL_USE_POSITION` |
| `controller.c` | `KA_PHI, KA_W, KA_TH, KA_THD, KA_Z` | acceleration-input gains. Redesign with `matlab/design_accel_input_LQR.m` |
| `controller.c` | `U_MAX, Z_MAX, FALL_LIMIT, U_SIGN` | wc clamp (**9** rad/s) / integrator clamp (**40**) / fall cutoff (0.6 rad) / drive sign (+1) |
| `controller.c` | `MT_E_MAX, MT_V_REF, MT_A_REF, MT_THD_BUSY, MT_W_BUSY, MT_HOLD` | moving target: 2 rad / 1.5 rad/s / 1.5 rad/s² / 0.5 rad/s / 4 rad/s / 0.5 s |
| `drive.c` | `DRIVE_V_MAX, DRIVE_TURN_MAX, DRIVE_TURN_ACC, DRIVE_TIMEOUT_N, DRIVE_ARM_HOLD_N` | drive limits: 0.10 m/s / 0.8 rad/s / 2 rad/s² / 0.5 s / 1 s |
| `controller.c` | `MT_V_DRIVE` | speed-mode safety clamp: 3 rad/s of wheel |
| `controller.c` | `TH_FF_DEFAULT, FF_W_FULL` | drive lean feed-forward: **0.8°** (live: `leanff`) / full at \|wref\| ≥ 0.5 rad/s |
| `observer_task.c` | `LOG_FREEZE_N` | ticks the ring log keeps recording after a drive command ends (200 = 1 s) |
| `pico_link.c` | `PICO_BAUD` | 38400 (USART1, PA9/PA10) |
| `controller.c` | `BL_B, BL_RATE, BL_HYS` | backlash inversion: **0 = off** (0.015 doubled the sway, run 4-9) / 3 rad/s / 0.05 rad/s |
| `motor.c` | `HEAD_KP, HEAD_DMAX` | heading hold: 2 (rad/s per rad of A−B) / ±1 rad/s split |
| `motor.c` | `HEAD_GYRO_ENABLE, HEAD_GYRO_SIGN, HEAD_GYRO_K, HEAD_GYRO_RMAX, WHEEL_R, TRACK_W` | gyro heading: on / +1 (roll test) / 1 /s / 1.5 wheel-rad/s of A−B (13°/s yaw) / 0.03425 m / 0.230 m |
| `observer.c` | `CF_TAU`, `GB_WIN`, `GB_STILL_PP` | complementary-filter time constant / bias window / stillness threshold |
| `IMU.c` | `IMU_THETA_OFFSET` | upright offset (−0.1301 since 2026-12-23; was −0.1791) |
| `motor.c` | `K_w, V_FRICTION, KP_V, KI_V, VEL_LOOP_ENABLE` | feed-forward **0.848 V·s/rad** and friction **1.87 V**, measured in real volts 2026-12-23 (V = 0.848·ω + 1.87, residual 0.03 V; 12.0 rad/s at 12 V unloaded). The PI gains are the old 1.5 / 15 × `VOLT_SCALE_2026_12_23` (12.38/21.2) = 0.876 / 8.76 |
| `motor.c` | `BATT_ARM_MIN, BATT_CUTOFF, BATT_V_D2` | 10.5 V (3.5 V/cell) arm block, 9.9 V (3.3 V/cell, 2 s filter) latched cutoff, D2 drop 0.4 V (unmeasured) |
| `observer_task.c` | `LOG_START_TH, ARM_RATE_TH, ARM_HOLD_N, LOG_N, LOG_RING` | arming gate / log length / ring mode |

### 8.9 What's left (to-do list, as of 2026-12-26)

The robot balances, holds its position and heading, and recovers from pushes. What remains
is refinement. Open items come first, in priority order; finished items are listed after
them with pointers to the details. Change one thing per run and keep each trace in
[`logs/`](logs/). Every firmware change means a flash and a hardware run, so follow the
protocol in §8.6.

#### Open

1. **The limit cycle: cause still unknown.** The robot sways steadily: period
   0.65–0.7 s, θ p-p about 0.025 rad, φ ±0.2 rad (±0.7 cm), u about ±2.7 rad/s. Every
   change so far has left it the same. It is small, so this is a refinement, not a
   fault.
   - **Backlash inversion was tried and made it worse** (run 4-9, 2026-12-23,
     `logs/2026-12-23_2355_accelLQR-v2_backlash015_41s.txt`). With `BL_B` 0.015 rad
     (`controller.c`), θ p-p was 0.057, against 0.025–0.028 without it. θ̇ std was 0.23
     against 0.10, and wc reversed 6.5 times a second against 2.5–2.8. Each kick across
     the dead zone jolts the body, which reverses wc again: the overcompensation signature
     in [`analysis/backlash_comp_sim.py`](analysis/backlash_comp_sim.py). So the dead
     zone that matters at a reversal is smaller than about 0.01 rad. In the model, play
     that small gives only a small fraction of the sway, so **backlash is probably not the
     main cause**. The code is kept with `BL_B` = 0 (off).
   - Earlier evidence, kept for the record. The model
     ([`analysis/limit_cycle_backlash.py`](analysis/limit_cycle_backlash.py)) reproduces
     the cycle's gain, phase and period only with backlash added. The free play measured
     at the tread was 3 mm (b ≈ 0.019 rad hidden from the encoder), but that is the
     unloaded play. In the model, lowering or fading `V_FRICTION` makes the cycle larger.
   - **Accelerometer leak ruled out** (run 4-10, 2026-12-24,
     `logs/2026-12-24_0010_accelLQR-v2_cftau3_35s.txt`). Replaying run 4-3's raw
     accelerometer and gyro through the filter offline: at the sway frequency, wheel
     acceleration puts an error of 0.0022 rad into the τ = 1 s tilt estimate (18% of the
     0.012 rad amplitude), and 0.0007 rad at τ = 3 s. With `CF_TAU` 3 s on the robot the
     sway did not shrink: gyro θ̇ std was 0.14 against 0.10, with the same 0.64–0.67 s
     period. (θ p-p read 0.036–0.039, partly because the τ = 3 estimate sees more of the
     true sway.) `CF_TAU` is back at 1 s. The mean θ was −0.043, so the battery had
     probably shifted again (item 2).
   - **Candidates left** (neither has a quick firmware test):
     - tyre or shaft compliance (a spring between motor and ground, rather than a dead
       zone);
     - the 0.64 rad/s encoder speed quantum in the per-wheel PI loops.

     The sway is ±0.7 cm and harmless, so this is paused.
2. **Battery: secured (2026-12-24).** It used to be held by friction and shift by a few mm,
   which moved the balance point from run to run (mean θ −0.043 to +0.006, z needed to
   stand still up to 26 and wandering). After it was secured, a 120 s standing run
   (run 5-4) needed z of only 0–10.5, and the dump's mean θ was −0.0016 rad. No re-trim
   of `IMU_THETA_OFFSET` (−0.1301) is needed yet (see item 3).
3. **Driving.** Requirement (from the operator, 2026-12-25): remote control with a
   joystick or arrow buttons, and no noticeable drift while standing. Exact positioning
   is not needed.

   **2026-12-24: tests 5-1 to 5-4.** Four floor tests
   over the ST-Link serial link, each with the same script: forward `drive 0.05 0` for
   4 s, hold 4 s, `drive 0 0.5` for 3 s, hold 3 s, `drive -0.05 0` for 4 s, hold 4 s, then
   one command to check the watchdog. Logs: `logs/2026-12-24_*_drivetest*`.
   - **Working:** the commands on the serial link, the 1 s arm hold, the 0.5 s watchdog,
     and turning. Each spin turned ψ by 1.52 rad about the robot's centre, with the gyro
     heading loop holding the result.
   - **Fixed along the way:** φ is the mean of both wheels (test 5-1: it was wheel A only,
     so a spin read as travel). z integrates while the target slides (test 5-3).
   - **Tests 5-2 and 5-3 (battery loose):** the robot sat pinned 2 rad (`MT_E_MAX`) from
     its target. The whole drive command is worth about 10 rad/s² of demand (5.4 from the
     capped position error, 4.7 from the speed error), less than 0.015 rad (0.85°) of
     tilt at 674 per rad, and the balance point was off ~2° and moving.
   - **Test 5-4 (battery secured): backward works, forward lags.**
     - Standing 120 s first: the robot stayed within ±1.3 cm, |e| ≤ 0.4 rad, never
       sliding. z swung slowly between 0 and 10.5 (period about 100 s).
     - Forward 4 s: the target moved +2.4 rad (8 cm), the robot only +0.4 rad, pinned
       2 rad behind. In the hold it crept on only as z fell to −9.
     - Spin: with the wheels turning, φ went 1.2 → 4.7 rad: it caught up and overshot.
     - Back 4 s: the target moved −4.4 rad and the robot followed −4.5 rad (15 cm).
     - Dump (later, standing): mean θ −0.0016 rad, θ̇ mean 0. z is not in the RAM log and
       was not polled at the time, so the tilt offset behind z ≈ 5 cannot be pinned down:
       it is at most ~0.4° and its sign is unconfirmed. **No trim for now.**
     - So the robot starts backward easily, but forward only once the wheels are already
       turning. Cause unknown: the 10 Hz status lines are too coarse.

   **2026-12-25: tests 5-5 to 5-12, standing readings, joystick tests (where it is up to).**
   All with the Pico fitted (not running a script), commands over the ST-Link. The RAM
   log gained φref, wref and z, and now freezes 1 s after a drive command (§8.6), so each
   dump holds the drive. Logs: `logs/2026-12-25_*`.
   - **Forward and back both lagged (5-5 to 5-9).** `drive 0.05 0` for 4 s moved the robot
     4–6 cm of 20, pinned 2 rad behind the target; backward (5-9) did not move at all.
     While crawling at 0.1–0.3 rad/s, or rocking in place (wheels ±1 rad/s every 0.6 s),
     it leaned 1–1.6° more than it did standing, and the raw accelerometer angle agreed,
     so the lean was real. The controller's terms summed to ~0: it was asking for that
     lean, and getting it, but not moving. Steady motion on flat ground needs no extra
     lean unless an outside force resists, and friction inside the motor, gearbox or
     axle cannot do it.
   - **The USB cable shifts the balance point, but was not the lag.** Facing the PC (5-7)
     it lagged the same. Standing with the cable on the floor needed z ≈ −10 (≈ 0.85° of
     lean); with the cable held up, z ≈ −1. Hold the cable up for every logged run.
   - **Lean feed-forward (5-10, 5-11).** 1.2°: 17 cm. 1.8°: it ran ahead for 1 s, then
     stuck at φ ≈ 1.7 rad for 2 s while leaning 2–2.5°: the resistance depended on
     position, which pointed at the wheels.
   - **Cause: a loose screw on one wheel**, found by the operator, letting the wheel rock
     on its hub (runout, and scrub under load). Tightened.
   - **After the fix, `leanff 0` (5-12):** 22 cm of 20. It stuck for ~1.2 s and broke free
     at +0.75° over its standing lean, then rolled at 2.2 rad/s with only +0.35°. No
     rocking. Overshot the stop by ~2.5 cm.
   - **Standing readings (cable up, no driving):** settled z −13.6 (5-12), −9.3, −4.5,
     then ~0, over ~10 minutes: a steady trend, not scatter, so **no fixed trim**. Once
     settled it held within ±7–8 mm. The roll-back on release (0 to 4.5 cm, 16–25 s to
     recover) grows with the z it has to find.
   - **Joystick-style tests** ([`tools/joystick_test.py`](tools/joystick_test.py): 1.5 s forward, 1.5 s back, 57° left and
     right at 0.5 rad/s, 1 s forward + 1 s back, 3 s stops; cable up):

     | | `leanff 0` | `leanff 0.8` |
     |---|---|---|
     | Forward 1.5 s (7.5 cm commanded) | ~1.6 cm, mostly after release | **~6 cm**, while held |
     | Back 1.5 s | ~0.5 cm | 2.5–3 cm |
     | Left / right 57° turn: travel | +8 / −12 cm | +4.5 / −5 cm |
     | Offset left after each stop | 5–7 cm, creeping | 2–3 cm, creeping |

     **`TH_FF_DEFAULT` is now 0.8°.** Backward being weaker, and the turns moving it
     forward on a left turn and back on a right one, both point at the two wheels or
     gearboxes having different friction.
   - **Next, in order (as of 2026-12-26; the robot drives by joystick, §8.2):**
     1. **Untethered drive and standing drift (the last check on the requirement).**
        The cable shifted the balance point, so test with the ST-Link unplugged. There is
        no serial log then: watch through the remote, which prints `bal`, `x` and `psi`
        at 2 Hz on its USB console. First add `z` to the status packet (`ble_proto.py`
        `TEL_FMT`/`pack_tel`/`unpack_tel`, printed in `remote.py`; reload both Picos), so
        the effort to stay put is visible too. Power the remote from a battery or power
        bank (wiring table, §8.2) if it should leave the PC. Stand it 2–3 minutes with
        the stick centred, then drive.
     2. **Regulator heat:** the LM7805 now also feeds the Pico W's radio. After 10–15
        minutes of running, check whether it is too hot to keep a finger on. If so, fit a
        12 V → 5 V buck module (≥ 1 A) on TP5/TP6/GND (see the power notes below).
     3. **Cold-start reading** (at the start of a session, robot cold): stand it up
        straight away (cable up) and read z. If it starts near −13 and drifts to 0 as it
        warms, the drift is thermal (the LM7805 drops ~7 V): move the heat or fit the
        buck module, not a trim. If it starts near 0, it was the wheel bedding in.
     4. **Wheels by hand:** power off, robot on its back, turn each wheel through its
        gearbox both ways and compare stiffness, rough spots and play. A difference would
        explain the weak backward and the turn shift (§8.9 item 3, joystick tests).
        Check both wheel screws again.
     5. **Push test while driving.** Raise `DRIVE_V_MAX` / `DRIVE_TURN_MAX` (and the
        remote's `V_CMD` / `TURN_CMD`) only after it.
     6. **Pico link, optional:** the PIO receiver drops a byte in ~3% of `status` lines
        (handled: bad lines are dropped). A lower `PICO_BAUD` (both ends) or a shorter
        status line would cut that. Status notifications over BLE did not arrive in the
        first test, but the robot program had died then; the remote reads instead, which
        works, so retrying notifications is optional.

   **Pico power rework and the 5 V regulator failure (2026-12-24).** As designed, the
   Pico's 3V3 pin (36) is tied to the Nucleo's 3.3 V and VSYS (39) is not connected, so
   the Pico would be powered backwards through its own regulator's output.
   - **Rework so far:** a wire from the VSYS pad straight to TP6 (+5 V rail: U2
     AMS1117-5.0 output, the 5 V LED D4/R4, the Nucleo's E5V, encoders, current sensors,
     IMU header, and the H-bridge's ENA/ENB through J5 pins 1 and 6), with no diode. The
     trace from C1 to pin 36 has been cut; continuity not yet confirmed (check C1 + pad to
     pin 36 with the Pico out: should be open).
   - **What went wrong:** the 5 V LED went out, then came back after reconnecting. Later
     both motors stopped (`VEL_STEP_TEST` and `HOLD_V_TEST`: full PWM on PA6/PA7/PB0/PB1,
     read over SWD, but no motion and no sound). TP6 read **7.85 V** (TP3 12.55, TP5 12.23)
     and U2 was too hot to touch. On the bare PCB, TP5–TP6 read 36 Ω with neither open to
     GND: U2 had failed with ~36 Ω from input to output. The L298's ENA/ENB inputs
     (7 V absolute max) were over-voltage, which stopped both motors.
   - **Fixed:** U2 replaced (2026-12-24; replaced again with an **LM7805** on 2026-12-25,
     TP6 5.0 V with the Pico fitted), TP6 5.0 V. Then checked: the Nucleo (3.26 V, boots, serial,
     battery sense), the IMU (gyro bias −0.0089 rad/s at boot), the H-bridge and both
     motors (`HOLD_V_TEST` 4 V: both wheels 2.5 rad/s, encoders within 2%). The current
     sensors are not checked yet.
   - **Still to do (the Pico is fitted and running since 2026-12-25):** the regulator
     (now an LM7805) is still linear, dropping ~7 V, and runs hot. With the Pico W's extra
     load it may be near its limit (the earlier LED dropout may have been thermal): heat
     check in item 3's list above. A 12 V → 5 V buck module (≥ 1 A) on
     TP5/TP6/GND is the better fix. Add a Schottky in the VSYS wire; until then, keep the
     robot battery on whenever the robot Pico's USB is plugged in (unplug the USB before
     switching the battery off). Confirm the 3V3 cut. TP6 read 5.0 V with the Pico
     fitted (2026-12-25). Keep GP6 an input: it is wired to
     PA5, which drives the Nucleo's green LED (the heartbeat).
4. **Robustness checks.**
   - **Surfaces:** every run so far was on one floor. Try a hard floor, carpet and a
     slight slope.
   - **Low battery:** the duty cycle compensates for battery voltage, but `K_w` and
     `V_FRICTION` were measured at one voltage (12.4 V).
   - **`BATT_V_D2`:** D2's drop (TP3 − TP5) measured 0.32 V (12.55 − 12.23, 2026-12-24,
     with the regulator faulty, so the load was not normal). The firmware uses 0.4 V;
     re-measure under normal load before changing it.
   - **Pushes:** recovered up to θ̇ ≈ 1.3 rad/s. The limit is set by `U_MAX` (9 rad/s,
     about 12 rad/s at most from the motor), not by the position loop.
5. **MATLAB simulations.** `run_balancingRobot_sim.m` and `run_balancingRobot_sim_PIL.m`
   now use the corrected r and Jc, but they still simulate the original velocity-input
   LQR and the KF. Change them to the acceleration-input LQR and the complementary filter,
   so the simulation matches the robot. Optionally re-identify the centre-of-mass height
   and mass: the model's λ is 5.94 /s, against 6.5 measured.
6. **Firmware housekeeping.** Still compiled in: the velocity-input and angle-only laws,
   the steady-state KF (it runs every tick and is only logged), and the test modes
   (`DIAG_TEST`, `MOTOR_CHAR_TEST`, `VEL_STEP_TEST`, `GYRO_AXIS_TEST`). Either remove
   them, or keep them behind their switches and list them in §8.
7. **Documentation and repo.**
   - **Fold §8 into §3–§4.** §3–§4 still describe the submitted design and firmware, so
     the README reads as "original plus amendments".
   - **CI build (optional):** a GitHub Actions job running `make` with xPack GCC 11.2.1
     on each push.
   - **Videos are not in git** (`.gitignore`). Store them somewhere stable with the same
     timestamps as the `logs/` files, so traces and videos can still be paired.

#### Done (2026-12-22 to 12-23)

Details are in §8.2, the knobs table, [`BRINGUP_TIMELINE.md`](BRINGUP_TIMELINE.md) and
the [`logs/`](logs/) index.

- **Battery sense and cutoff.** The battery sense read a floating pin; the divider is on
  PA4. The firmware now refuses to arm below 10.5 V. Below 9.9 V (2 s filter) the drive
  stops, latched until reboot. Battery voltage is printed at boot and in the log header.
- **Motor re-measured in real volts:** V = 0.848·ω + 1.87 V
  (`logs/2026-12-23_1433_motorchar_realvolts.txt`).
- **IMU init hang at boot.** `IMU_init()` now runs in the observer thread and retries.
- **Balance-point drift.** Fixed by re-trimming `IMU_THETA_OFFSET` −0.1791 → −0.1301. The
  next run balanced 207 s. Most of the offset is accelerometer bias (accel Z reads −1.35
  m/s² off), not the mounting angle.
- **Push recovery.** `U_MAX` 6 → 9 and `Z_MAX` 20 → 40.
- **Moving-target position loop.** It fixed the fall on the run-back after a big push
  (run 4-4 → 4-5).
- **Per-wheel speed loops and encoder heading hold.** Wheel B used to be open-loop and ran
  8–11% fast, so the robot turned (runs 4-5, 4-6).
- **Gyro heading hold.** Yaw is gyro X, left positive. A slow outer loop moves the
  encoder hold's target. Run 4-8: a 34° twist where the tyres slid was undone in 2 s.
  The roll test confirmed the sign, and the encoders read 0.9× the gyro's yaw.
- **Wheel radius.** The model's r = 0.0685 m was the wheel diameter. r = 0.03425 m and
  track 230 mm are now measured. With the Jc double count also fixed, the model nearly
  matches the robot (λ 5.94 against 6.5, c 0.165 against 0.18). The MATLAB scripts in
  `matlab/` use the corrected values. Distances in these docs were halved to match.
- **Housekeeping.**
  - The int16 RAM log cut RAM use from 88.7% to 74.9%; it is now 78% with the heading
    columns.
  - The `getRotation` printf bug is fixed.
  - `wmeasB` now has the same sign as wheel A.
  - `design_accel_input_LQR.m` has been run in MATLAB R2025a and reproduces the firmware
    gains.
